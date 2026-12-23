//! Free rigid bodies in potential flow: `ChFsiSystemTDPF` with its sequential exchange
//! (`ChFsiInterfaceTDPF`) and the infinite-frequency added mass of `ChLoadHydrodynamics`
//! (`AddedMassFrame::INERTIAL`) in a `ChSystemNSC` stepped by the Euler implicit
//! linearized integrator with the mass inverse that the Barzilai-Borwein solver uses.
//!
//! Form of the coupled added mass: each body `i` has the generalized velocity
//! `u_i = (v_i, w_i)`, the absolute velocity of its center of mass and the angular velocity
//! in body axes, as `ChBody` has. With `T_i = diag(I, R_i)` (center of mass at the body
//! reference) and the 6 × 6N added-mass rows `A_i` of the file, shifted to the hydrodynamic
//! reference points at initialization (`ShiftBlocks`), the system mass matrix is
//! `M = diag(m_i I, J_i) + [T_i^T A_ij T_j]`, a full 6N × 6N matrix evaluated at the
//! rotation of the start of each step. One step of length `h` from `t`:
//!
//! 1. the fluid evaluates the loads `F_i, τ_i` at the states of time `t`;
//! 2. `M u⁺ = M u + h (m_i g + F_i, R_iᵀ τ_i - w_i × J_i w_i)` is solved for `u⁺`;
//! 3. `x_i⁺ = x_i + h v_i⁺` and `q_i⁺ = q_i ⊗ q(h w_i⁺)` (`ChBody::IntStateIncrement`).
//!
//! The centripetal term of `ChLoadHydrodynamics` vanishes because the bodies have their
//! reference at the center of mass. Units: kg, kg·m², m, s, N, N·m.
//!
//! Not ported: joints and other constraints between the bodies (the added mass enters
//! only this unconstrained system), `ChFsiSystemTDPF::SetBodyAddedMassBlocks` (a change of
//! the added mass after initialization) and other integrators than Euler implicit
//! linearized.
use super::hydro::{BodyForce, BodyState, HydroModel};
use crate::dense::solve_general;
use crate::math::{Quat, Vec3};

/// One free `ChBody`, with its reference frame at the center of mass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloatingBody {
    /// Mass (kg) and inertia about the center of mass in body axes, row-major (kg·m²).
    pub mass: f64,
    pub inertia: [[f64; 3]; 3],
    pub position: Vec3,
    pub rotation: Quat,
    /// Absolute velocity (m/s) and angular velocity in body axes (rad/s).
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
}

impl FloatingBody {
    fn rotation_matrix(&self) -> [[f64; 3]; 3] {
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| self.rotation.rotate(e));
        [[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]]
    }

    fn state(&self) -> BodyState {
        BodyState {
            position: self.position,
            rotation: self.rotation,
            velocity: self.velocity,
            angular_velocity: self.rotation.rotate(self.angular_velocity),
        }
    }
}

/// The multibody side of a TDPF co-simulation: bodies, gravity and the shifted added mass.
#[derive(Clone, Debug)]
pub struct FloatingSystem {
    model: HydroModel,
    bodies: Vec<FloatingBody>,
    initial: Vec<FloatingBody>,
    gravity: Vec3,
    /// 6N × 6N added mass in the inertial frame at the reference points, row-major.
    added: Vec<f64>,
    time: f64,
}

fn mul6(a: &[[f64; 6]; 6], b: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..6).fold(0., |s, k| s + a[i][k] * b[k][j])))
}

fn transpose6(a: &[[f64; 6]; 6]) -> [[f64; 6]; 6] {
    std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
}

impl FloatingSystem {
    /// `ChFsiSystemTDPF::Initialize` for the bodies of `model` (in order), with gravity
    /// `gravity` (m/s²) of the multibody system and the optional hydrodynamic reference
    /// points (`SetHydroReferencePoints`, in body axes, m). `Err` names the reason: a count
    /// of bodies or reference points that does not match the model, an added mass that is
    /// not 6 × 6N for N bodies (`ChLoadHydrodynamics` throws), a nonpositive mass, an
    /// inertia that is not symmetric positive definite, a rotation that is not a unit
    /// quaternion or nonfinite input.
    pub fn new(
        model: HydroModel,
        bodies: Vec<FloatingBody>,
        gravity: Vec3,
        reference_points: &[Vec3],
    ) -> Result<Self, String> {
        let n = model.bodies();
        if bodies.len() != n {
            return Err(format!("{} bodies for a model of {n} bodies", bodies.len()));
        }
        if !(reference_points.is_empty() || reference_points.len() == n) {
            return Err(format!(
                "{} hydro reference points for {n} bodies",
                reference_points.len()
            ));
        }
        if !gravity.is_finite() || !reference_points.iter().all(|p| p.is_finite()) {
            return Err("gravity and reference points must be finite".into());
        }
        for (i, b) in bodies.iter().enumerate() {
            let j = b.inertia;
            let det = j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
                - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
                + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0]);
            let symmetric = (0..3).all(|r| (0..3).all(|c| j[r][c] == j[c][r]));
            let minor = j[0][0] * j[1][1] - j[0][1] * j[1][0];
            if !(b.mass > 0. && b.mass.is_finite()) {
                return Err(format!("body {i}: the mass must be positive and finite"));
            }
            if !(symmetric && j[0][0] > 0. && minor > 0. && det > 0. && det.is_finite()) {
                return Err(format!(
                    "body {i}: the inertia must be symmetric positive definite"
                ));
            }
            if !(b.position.is_finite() && b.velocity.is_finite() && b.angular_velocity.is_finite())
            {
                return Err(format!("body {i}: position and velocities must be finite"));
            }
            if !b.rotation.is_finite() || (b.rotation.norm() - 1.).abs() > 1e-9 {
                return Err(format!("body {i}: the rotation must be a unit quaternion"));
            }
        }
        // ShiftBlocks with ComputeShiftTransformation(body, point, INERTIAL).
        let shifts: Vec<[[f64; 6]; 6]> = (0..n)
            .map(|i| {
                let mut s: [[f64; 6]; 6] =
                    std::array::from_fn(|r| std::array::from_fn(|c| if r == c { 1. } else { 0. }));
                if let Some(&p) = reference_points.get(i) {
                    let d = bodies[i].rotation.rotate(p);
                    let skew = [[0., -d.z, d.y], [d.z, 0., -d.x], [-d.y, d.x, 0.]];
                    for r in 0..3 {
                        for c in 0..3 {
                            s[r][3 + c] = -skew[r][c];
                        }
                    }
                }
                s
            })
            .collect();
        let n6 = 6 * n;
        let mut added = vec![0.; n6 * n6];
        for i in 0..n {
            let row = model
                .added_mass_row(i)
                .ok_or_else(|| format!("body {i}: no added mass"))?;
            let cols = row.len() / 6;
            // ChLoadHydrodynamics throws for a block that is not 6 × 6N.
            if cols != n6 {
                return Err(format!(
                    "body {i}: the added mass is 6 × {cols}, ChLoadHydrodynamics needs 6 × {n6}"
                ));
            }
            for j in 0..n {
                let c0 = 6 * j;
                let a: [[f64; 6]; 6] =
                    std::array::from_fn(|r| std::array::from_fn(|c| row[r * cols + c0 + c]));
                let a = if reference_points.is_empty() {
                    a
                } else {
                    mul6(&mul6(&transpose6(&shifts[i]), &a), &shifts[j])
                };
                for r in 0..6 {
                    for c in 0..6 {
                        added[(6 * i + r) * n6 + 6 * j + c] = a[r][c];
                    }
                }
            }
        }
        if !added.iter().all(|v| v.is_finite()) {
            return Err("the shifted added mass is not finite".into());
        }
        Ok(Self {
            model,
            initial: bodies.clone(),
            bodies,
            gravity,
            added,
            time: 0.,
        })
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn bodies(&self) -> &[FloatingBody] {
        &self.bodies
    }

    pub fn model(&self) -> &HydroModel {
        &self.model
    }

    /// Back to the initial bodies, time 0 and an empty radiation history.
    pub fn reset(&mut self) {
        self.bodies = self.initial.clone();
        self.model.reset();
        self.time = 0.;
    }

    /// The system mass matrix `M` of the module documentation (6N × 6N, row-major).
    pub fn mass_matrix(&self) -> Vec<f64> {
        let n = self.bodies.len();
        let n6 = 6 * n;
        let t: Vec<[[f64; 6]; 6]> = self
            .bodies
            .iter()
            .map(|b| {
                let r = b.rotation_matrix();
                std::array::from_fn(|i| {
                    std::array::from_fn(|j| match (i < 3, j < 3) {
                        (true, true) => f64::from(i == j),
                        (false, false) => r[i - 3][j - 3],
                        _ => 0.,
                    })
                })
            })
            .collect();
        let mut m = vec![0.; n6 * n6];
        for i in 0..n {
            for j in 0..n {
                let a: [[f64; 6]; 6] = std::array::from_fn(|r| {
                    std::array::from_fn(|c| self.added[(6 * i + r) * n6 + 6 * j + c])
                });
                let block = mul6(&mul6(&transpose6(&t[i]), &a), &t[j]);
                for r in 0..6 {
                    for c in 0..6 {
                        m[(6 * i + r) * n6 + 6 * j + c] = block[r][c];
                    }
                }
            }
            let b = &self.bodies[i];
            for k in 0..3 {
                m[(6 * i + k) * n6 + 6 * i + k] += b.mass;
                for c in 0..3 {
                    m[(6 * i + 3 + k) * n6 + 6 * i + 3 + c] += b.inertia[k][c];
                }
            }
        }
        m
    }

    /// One co-simulation step of length `h` (s): the loads of the fluid at the current
    /// states, then one multibody step. Returns those loads. `None` (state unchanged) for
    /// a nonpositive or nonfinite step, a rejected fluid evaluation, a singular mass
    /// matrix or a nonfinite result.
    pub fn step(&mut self, h: f64) -> Option<Vec<BodyForce>> {
        if !(h > 0. && h.is_finite()) || !(self.time + h).is_finite() {
            return None;
        }
        let states: Vec<BodyState> = self.bodies.iter().map(FloatingBody::state).collect();
        let (loads, pending) = self.model.prepare(&states, self.time)?;
        let n6 = 6 * self.bodies.len();
        let m = self.mass_matrix();
        let u: Vec<f64> = self
            .bodies
            .iter()
            .flat_map(|b| {
                [
                    b.velocity.x,
                    b.velocity.y,
                    b.velocity.z,
                    b.angular_velocity.x,
                    b.angular_velocity.y,
                    b.angular_velocity.z,
                ]
            })
            .collect();
        let mut rhs = vec![0.; n6];
        for (i, (b, f)) in self.bodies.iter().zip(&loads).enumerate() {
            let force = self.gravity * b.mass + f.force;
            let torque = b.rotation.conjugate().rotate(f.torque);
            let w = b.angular_velocity;
            let jw = Vec3::new(
                b.inertia[0][0] * w.x + b.inertia[0][1] * w.y + b.inertia[0][2] * w.z,
                b.inertia[1][0] * w.x + b.inertia[1][1] * w.y + b.inertia[1][2] * w.z,
                b.inertia[2][0] * w.x + b.inertia[2][1] * w.y + b.inertia[2][2] * w.z,
            );
            let moment = torque - w.cross(jw);
            rhs[6 * i..6 * i + 6].copy_from_slice(
                &[force.x, force.y, force.z, moment.x, moment.y, moment.z].map(|v| h * v),
            );
        }
        for (r, rhs) in rhs.iter_mut().enumerate() {
            *rhs += (0..n6).fold(0., |s, c| s + m[r * n6 + c] * u[c]);
        }
        let next = solve_general(&m, &rhs, n6)?;
        if !next.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut bodies = self.bodies.clone();
        for (i, b) in bodies.iter_mut().enumerate() {
            let u = &next[6 * i..6 * i + 6];
            b.velocity = Vec3::new(u[0], u[1], u[2]);
            b.angular_velocity = Vec3::new(u[3], u[4], u[5]);
            b.position += h * b.velocity;
            b.rotation = b.rotation * Quat::from_rotation_vector(h * b.angular_velocity)?;
            if !b.position.is_finite() || !b.rotation.is_finite() {
                return None;
            }
        }
        self.bodies = bodies;
        self.model.commit(pending);
        self.time += h;
        Some(loads)
    }
}
