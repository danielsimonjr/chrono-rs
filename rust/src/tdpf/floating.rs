//! Free rigid bodies in potential flow: `ChFsiSystemTDPF` with its sequential exchange
//! (`ChFsiInterfaceTDPF`) and the infinite-frequency added mass of `ChLoadHydrodynamics`
//! (`AddedMassFrame::INERTIAL`) in a `ChSystemNSC` stepped by the Euler implicit
//! linearized integrator with the mass inverse that the Barzilai-Borwein solver uses.
//!
//! Form of the coupled added mass: each body `i` has the generalized velocity
//! `u_i = (v_i, w_i)`, the absolute velocity of its center of mass and the angular velocity
//! in body axes, as `ChBody` has. With `T_i` mapping this velocity to world
//! velocity and spin at the reference origin and the 6 × 6N added-mass rows `A_i` shifted
//! to that origin at initialization (`ShiftBlocks`), the system mass matrix is
//! `M = diag(m_i I, J_i) + [T_i^T A_ij T_j]`, a full 6N × 6N matrix evaluated at the
//! rotation of the start of each step. One step of length `h` from `t`:
//!
//! 1. the fluid evaluates the loads `F_i, τ_i` at the states of time `t`;
//! 2. `M u⁺ = M u + h (m_i g + F_i, R_iᵀ τ_i - w_i × J_i w_i)` is solved for `u⁺`;
//! 3. `x_i⁺ = x_i + h v_i⁺` and `q_i⁺ = q_i ⊗ q(h w_i⁺)` (`ChBody::IntStateIncrement`).
//!
//! For an offset reference, step 2 also adds `h` times the centripetal term
//! of [AddedMass::force] to the mechanical RHS. Units: kg, kg·m², m, s, N, N·m.
//!
//! With links ([FloatingSystem::set_links], module `constraints`), step 2 becomes the
//! saddle-point system of the Euler implicit linearized step with a direct solver:
//! `M u⁺ − Cqᵀ λ = M u + h f` and `Cq u⁺ = −clamp(C / h)`, solved through the Schur
//! complement `Cq M⁻¹ Cqᵀ`; the springs add their forces to `f`.
//!
//! [FloatingSystem::set_added_mass_blocks] replaces the added mass after initialization as
//! `ChFsiSystemTDPF::SetBodyAddedMassBlocks` does: the new 6 × 6N rows enter as given, in the
//! inertial frame about the body references, without the shift to the reference points.
//!
//! For rigid YAML models selecting projected Euler, step 2 uses the unclamped
//! gap. After step 3 a single Newton correction projects the poses in the mass
//! metric. The velocity, its reactions and the fluid history are retained.
//! Fully implicit Euler re-evaluates mechanical loads, added mass and constraints
//! at each Newton iterate, holding the exchanged fluid wrench for the step.
//! HHT uses the same trial assembly with acceleration and reaction history
//! and a separate integrated command for each speed motor.
mod implicit;
use super::added_mass::{shift_transformation, AddedMass, AddedMassFrame, Pose};
use super::constraints::{self, Compiled, FloatingLink};
use super::hydro::{BodyForce, BodyState, HydroModel};
use crate::dense::solve_general;
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::fluid::FloatingAssembly;

/// State of one `ChBody` at its center of mass.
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
    fn pose(&self, reference_to_com: Frame) -> Pose {
        let frame = Frame::new(self.position, self.rotation);
        Pose {
            com: frame,
            reference: frame * reference_to_com,
            angular_velocity: self.rotation.rotate(self.angular_velocity),
        }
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
    /// Added mass in the inertial frame about the body references.
    added: AddedMass,
    // Body reference frames relative to the COM, in hydrodynamic order.
    reference_to_com: Vec<Frame>,
    // Fixed bodies still occupy their slots in the fluid file and the output.
    fixed: Vec<usize>,
    time: f64,
    links: Vec<Compiled>,
    pub(crate) yaml_loads: crate::mbs_yaml::fluid::FloatingLoads,
    pub(crate) assembly: Option<Box<FloatingAssembly>>,
    initial_assembly: Option<Box<FloatingAssembly>>,
    // Active joint rows in link order. Springs do not contribute rows.
    multipliers: Vec<f64>,
    /// Clamp of `C / h` in the constraint rows (m/s), `ChSystem::SetMaxPenetrationRecoverySpeed`.
    recovery: f64,
    // Only selected through the rigid YAML multibody integrator.
    pub(crate) projected: bool,
    pub(crate) implicit: Option<crate::timestepper::ImplicitControls>,
    hht: Option<implicit::History>,
}

/// `M u = r` with `Cq u = b`: `u* = M⁻¹ r`, `(Cq M⁻¹ Cqᵀ) λ = Cq u* − b`, `u = u* − M⁻¹ Cqᵀ λ`.
/// The Schur complement is scaled by its largest diagonal entry before the solve.
fn solve_saddle(m: &[f64], r: &[f64], cq: &[Vec<f64>], b: &[f64]) -> Option<(Vec<f64>, Vec<f64>)> {
    let n = r.len();
    let k = cq.len();
    if k == 0 {
        return Some((solve_general(m, r, n)?, Vec::new()));
    }
    let w = k + 1;
    let mut right = vec![0.; n * w];
    for i in 0..n {
        right[i * w] = r[i];
        for (j, row) in cq.iter().enumerate() {
            right[i * w + 1 + j] = row[i];
        }
    }
    let x = solve_general(m, &right, n)?;
    let mut schur = vec![0.; k * k];
    let mut g = vec![0.; k];
    for (a, row) in cq.iter().enumerate() {
        g[a] = (0..n).fold(0., |s, i| s + row[i] * x[i * w]) - b[a];
        for c in 0..k {
            schur[a * k + c] = (0..n).fold(0., |s, i| s + row[i] * x[i * w + 1 + c]);
        }
    }
    let scale = (0..k).fold(0., |s: f64, a| s.max(schur[a * k + a].abs()));
    if !(scale > 0. && scale.is_finite()) {
        return None;
    }
    schur
        .iter_mut()
        .chain(g.iter_mut())
        .for_each(|v| *v /= scale);
    let lambda = solve_general(&schur, &g, k)?;
    Some((
        (0..n)
            .map(|i| x[i * w] - (0..k).fold(0., |s, c| s + x[i * w + 1 + c] * lambda[c]))
            .collect(),
        lambda,
    ))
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
        Self::with_dry_bodies(
            model,
            bodies,
            gravity,
            reference_points,
            vec![Frame::IDENTITY; n],
            Vec::new(),
        )
    }

    /// FSI wrappers can attach moving bodies to a floating structure without
    /// adding them to the hydrodynamic file. Keep those bodies after the wet ones.
    pub(crate) fn with_dry_bodies(
        model: HydroModel,
        bodies: Vec<FloatingBody>,
        gravity: Vec3,
        reference_points: &[Vec3],
        reference_to_com: Vec<Frame>,
        fixed: Vec<usize>,
    ) -> Result<Self, String> {
        let n = model.bodies();
        if fixed.iter().any(|&i| i >= n) {
            return Err("fixed slot outside the hydrodynamic model".into());
        }
        if reference_to_com.len() != n {
            return Err(format!("expected {n} wet reference frames"));
        }
        if !(n..=super::added_mass::MAX_BODIES).contains(&bodies.len()) {
            return Err(format!(
                "expected {n} to {} bodies, got {}",
                super::added_mass::MAX_BODIES,
                bodies.len()
            ));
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
        let n6 = 6 * n;
        let rows = (0..n)
            .map(|i| {
                let row = model
                    .added_mass_row(i)
                    .ok_or_else(|| format!("body {i}: no added mass"))?;
                // ChLoadHydrodynamics throws for a block that is not 6 × 6N.
                if row.len() != 6 * n6 {
                    return Err(format!(
                        "body {i}: the added mass is 6 × {}, ChLoadHydrodynamics needs 6 × {n6}",
                        row.len() / 6
                    ));
                }
                Ok(row.to_vec())
            })
            .collect::<Result<Vec<_>, _>>()?;
        let mut added = AddedMass::new(&rows, AddedMassFrame::Inertial)?;
        if !reference_points.is_empty() {
            let shifts: Vec<_> = bodies
                .iter()
                .zip(reference_points)
                .zip(&reference_to_com)
                .map(|((b, &p), &reference)| {
                    let rotation = if reference.rotation == Quat::IDENTITY {
                        b.rotation
                    } else {
                        b.pose(reference).reference.rotation
                    };
                    shift_transformation(rotation, p, AddedMassFrame::Inertial)
                })
                .collect();
            added.shift(&shifts)?;
        }
        Ok(Self {
            model,
            initial: bodies.clone(),
            bodies,
            gravity,
            added,
            reference_to_com,
            fixed,
            time: 0.,
            links: Vec::new(),
            yaml_loads: Default::default(),
            assembly: None,
            initial_assembly: None,
            multipliers: Vec::new(),
            recovery: 0.6,
            projected: false,
            implicit: None,
            hht: None,
        })
    }

    /// Constraint forces in ChLinkLock row order after a successful step.
    pub(crate) fn joint_multipliers(&self) -> Option<&[f64]> {
        (self.time > 0.).then_some(&self.multipliers)
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// Hydrodynamic bodies in file order, then any dry bodies in multibody order.
    pub fn bodies(&self) -> &[FloatingBody] {
        &self.bodies
    }

    pub fn model(&self) -> &HydroModel {
        &self.model
    }

    /// Joints and springs between the bodies ([FloatingLink], at most
    /// [constraints::MAX_LINKS]), with markers at the current poses, before the first step,
    /// and the clamp `recovery` (m/s, positive) of `C / h`. `Err` (links kept) after the first
    /// step, for an invalid link or when YAML rods, cables, bushings, rotational springs or motors depend on the installed links.
    pub fn set_links(&mut self, links: &[FloatingLink], recovery: f64) -> Result<(), String> {
        if self.assembly.is_some() {
            return Err(
                "cannot replace links of a YAML assembly with rods, cables, bushings, rotational springs or motors"
                    .into(),
            );
        }
        self.set_links_with_springs(links, recovery, None)
    }

    // ChParserMbsYAML applies each TSDA's free length and force functor after
    // Initialize. Manually installed FloatingLink springs keep their automatic rest length.
    pub(crate) fn set_links_with_springs(
        &mut self,
        links: &[FloatingLink],
        recovery: f64,
        springs: Option<&[&crate::tsda::ForceLaw]>,
    ) -> Result<(), String> {
        if self.time != 0. {
            return Err("links are set before the first step".into());
        }
        if !(recovery > 0. && recovery.is_finite()) {
            return Err("the recovery speed must be positive and finite".into());
        }
        self.links = constraints::compile(links, &self.bodies, springs)?;
        self.recovery = recovery;
        Ok(())
    }

    /// `ChFsiSystemTDPF::SetBodyAddedMassBlocks` (`ChLoadHydrodynamics::SetBodyAddedMassBlocks`):
    /// one 6 × 6N block per hydrodynamic body (N excludes dry bodies, row-major, kg, kg·m and kg·m²) replaces the added mass from the
    /// next step on, unshifted. `Err` (added mass kept) for a count or size that differs (the C++
    /// asserts) or a nonfinite value. The blocks stay through [Self::reset].
    pub fn set_added_mass_blocks(&mut self, blocks: &[Vec<f64>]) -> Result<(), String> {
        self.added.set_blocks(blocks)
    }

    pub(crate) fn install_assembly(&mut self, state: FloatingAssembly) {
        self.assembly = Some(Box::new(state));
        self.initial_assembly.clone_from(&self.assembly);
    }

    /// Set a YAML motor controller position, speed, force or torque.
    pub fn set_actuation(&mut self, name: &str, value: f64) -> Option<()> {
        self.assembly.as_mut()?.set_actuation(name, value)
    }

    /// Set a named YAML controller force or torque in the axes selected by `local_load`.
    /// Unknown names and nonfinite vectors leave the previous command unchanged.
    pub fn set_load(&mut self, controller: &str, value: Vec3) -> Option<()> {
        self.yaml_loads.set_load(controller, value)
    }

    /// Restore the initial bodies, zero time, empty radiation history and zero controller commands.
    pub fn reset(&mut self) {
        self.bodies = self.initial.clone();
        self.model.reset();
        self.yaml_loads.reset();
        self.assembly.clone_from(&self.initial_assembly);
        self.multipliers.clear();
        if self.hht.is_some() {
            self.enable_hht();
        }
        self.time = 0.;
    }

    fn wet_poses(&self, bodies: &[FloatingBody]) -> Vec<Pose> {
        bodies
            .iter()
            .zip(&self.reference_to_com)
            .map(|(b, &r)| b.pose(r))
            .collect()
    }

    /// The full system mass matrix `M` (6N × 6N, row-major) before excluding
    /// fixed body coordinates from the mechanical solve.
    pub fn mass_matrix(&self) -> Vec<f64> {
        self.mass_matrix_at(&self.wet_poses(&self.bodies))
    }

    fn mass_matrix_at(&self, poses: &[Pose]) -> Vec<f64> {
        let n6 = 6 * self.bodies.len();
        let wet = self.model.bodies();
        // Added mass couples only the hydrodynamic bodies. Preserve the full
        // leading block, including off-diagonal interactions, at the new stride.
        let width = 6 * wet;
        let mut m = self
            .added
            .matrix(poses)
            .unwrap_or_else(|| vec![0.; width * width]);
        if width < n6 {
            m.resize(n6 * n6, 0.);
            for row in (0..width).rev() {
                let old = row * width;
                let new = row * n6;
                m.copy_within(old..old + width, new);
                m[new + width..new + n6].fill(0.);
            }
        }
        for (i, b) in self.bodies.iter().enumerate() {
            for k in 0..3 {
                m[(6 * i + k) * n6 + 6 * i + k] += b.mass;
                for c in 0..3 {
                    m[(6 * i + 3 + k) * n6 + 6 * i + 3 + c] += b.inertia[k][c];
                }
            }
        }
        m
    }

    fn hold_fixed(&self, m: &mut [f64], rhs: &mut [f64], cq: &mut [Vec<f64>]) {
        let n6 = rhs.len();
        // Enforce zero increments at fixed slots without renumbering
        // hydrodynamic blocks, dry payloads or joint columns.
        for &i in &self.fixed {
            for k in 6 * i..6 * i + 6 {
                for row in m.chunks_exact_mut(n6) {
                    row[k] = 0.;
                }
                m[k * n6..(k + 1) * n6].fill(0.);
                m[k * n6 + k] = 1.;
                rhs[k] = 0.;
                for row in cq.iter_mut() {
                    row[k] = 0.;
                }
            }
        }
    }

    // One Newton correction at the tentative poses. Use the physical
    // and added masses as the metric, without stiffness or damping.
    fn project_positions(
        &self,
        bodies: &mut [FloatingBody],
        h: f64,
        assembly: Option<&FloatingAssembly>,
        multipliers: &[f64],
    ) -> Option<()> {
        let n6 = 6 * bodies.len();
        let (mut cq, mut gaps) = constraints::rows(&self.links, bodies, 1., f64::INFINITY)?;
        if let Some(state) = assembly {
            // Trial motor history belongs to this evaluation only. Commit
            // the step once using the corrected bodies and velocity reactions.
            let mut trial = state.clone();
            trial.advance(bodies, h, multipliers)?;
            trial.projection_rows(n6, &mut cq, &mut gaps)?;
        }
        let mut mass = self.mass_matrix_at(&self.wet_poses(bodies));
        let mut rhs = vec![0.; n6];
        self.hold_fixed(&mut mass, &mut rhs, &mut cq);
        let (delta, _) = solve_saddle(&mass, &rhs, &cq, &gaps)?;
        for (i, (b, du)) in bodies.iter_mut().zip(delta.as_chunks::<6>().0).enumerate() {
            if self.fixed.contains(&i) {
                continue;
            }
            b.position += Vec3::new(du[0], du[1], du[2]);
            b.rotation = b.rotation * Quat::from_rotation_vector(Vec3::new(du[3], du[4], du[5]))?;
            if !b.position.is_finite() || !b.rotation.is_finite() {
                return None;
            }
        }
        Some(())
    }

    fn forces(
        &self,
        bodies: &[FloatingBody],
        poses: &[Pose],
        loads: &[BodyForce],
        time: f64,
        h: f64,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        let n6 = 6 * bodies.len();
        let mut rhs = vec![0.; n6];
        let mut applied = vec![0.; n6];
        for (i, (b, f)) in bodies.iter().zip(loads).enumerate() {
            let force = self.gravity * b.mass + f.force;
            // ChBodyFrame::AccumulateTorque stores the fluid torque in local axes at exchange.
            let torque = self.bodies[i].rotation.conjugate().rotate(f.torque);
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
        // ChLoadHydrodynamics::IntLoadResidual_F acts on all wet slots,
        // including cross-body blocks. It is separate from the SEA wrench.
        if self
            .reference_to_com
            .iter()
            .any(|f| f.position != Vec3::ZERO)
        {
            let residual = self.added.force(poses)?;
            applied[..residual.len()].copy_from_slice(&residual);
        }
        constraints::spring_forces(&self.links, bodies, &mut applied);
        // HHT also evaluates the force at the accepted state before
        // scattering any trials. Only that first evaluation uses the old load.
        self.yaml_loads
            .add_to(bodies, time, time == self.time, &mut applied)?;
        Some((rhs, applied))
    }

    /// One co-simulation step of length `h` (s): the loads of the fluid at the current
    /// states, then one multibody step. Returns one fluid load per body,
    /// zero for each dry body. `None` (state unchanged) for
    /// a nonpositive or nonfinite step, a rejected fluid evaluation, a singular mass
    /// matrix or a nonfinite result.
    pub fn step(&mut self, h: f64) -> Option<Vec<BodyForce>> {
        if !(h > 0. && h.is_finite()) || !(self.time + h).is_finite() {
            return None;
        }
        let states: Vec<BodyState> = self.bodies[..self.model.bodies()]
            .iter()
            .map(FloatingBody::state)
            .collect();
        let (mut loads, pending) = self.model.prepare(&states, self.time, Some(h))?;
        loads.resize(self.bodies.len(), BodyForce::default());
        if let Some(controls) = self.implicit {
            self.step_implicit(h, &loads, controls)?;
            self.yaml_loads.commit();
            self.model.commit(pending);
            self.time += h;
            return Some(loads);
        }
        if let Some(coupled) = self.assembly.as_ref().filter(|a| a.has_cables()) {
            let mut trial = coupled.clone();
            let mut bodies = self.bodies.clone();
            trial.step_cables(
                h,
                &self.added,
                self.projected,
                &loads,
                &self.yaml_loads,
                &mut bodies,
            )?;
            self.yaml_loads.commit();
            self.assembly = Some(trial);
            self.bodies = bodies;
            self.model.commit(pending);
            self.time += h;
            return Some(loads);
        }
        let n6 = 6 * self.bodies.len();
        let mut poses = self.wet_poses(&self.bodies);
        let mut m = self.mass_matrix_at(&poses);
        let mut u: Vec<f64> = self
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
        // ChLoadHydrodynamics gathers only active coordinates. Keep the
        // original rates for SEA-Stack, but omit them from both Mv and the
        // centripetal residual, including their action on other bodies.
        for &i in &self.fixed {
            poses[i].angular_velocity = Vec3::ZERO;
            u[6 * i..6 * i + 6].fill(0.);
        }
        let (mut rhs, mut applied) = self.forces(&self.bodies, &poses, &loads, self.time, h)?;
        // ChSystem only clamps C/h for linearized Euler.
        let recovery = if self.projected {
            f64::INFINITY
        } else {
            self.recovery
        };
        let (mut cq, mut qc) = constraints::rows(&self.links, &self.bodies, h, recovery)?;
        let lock_count = cq.len();
        let mut assembly = self.assembly.clone();
        if let Some(state) = assembly.as_mut() {
            state.apply_forces(&mut applied)?;
            state.append_rows(n6, Some((h, recovery)), &mut cq, &mut qc)?;
        }
        for (r, rhs) in rhs.iter_mut().enumerate() {
            *rhs += h * applied[r];
            *rhs += (0..n6).fold(0., |s, c| s + m[r * n6 + c] * u[c]);
        }
        // The old momentum uses the physical and added masses alone.
        if let Some(state) = &assembly {
            state.add_bushing_blocks([h, h * h], n6, &mut m)?;
        }
        self.hold_fixed(&mut m, &mut rhs, &mut cq);
        let (next, mut multipliers) = solve_saddle(&m, &rhs, &cq, &qc)?;
        // Our Schur solve subtracts Cqᵀ λ. StateSolveCorrection returns the
        // opposite impulse, then EulerImplicitLinearized divides it by dt.
        for value in &mut multipliers {
            *value = -*value / h;
        }
        if !next.iter().chain(&multipliers).all(|v| v.is_finite()) {
            return None;
        }
        let mut bodies = self.bodies.clone();
        for (i, b) in bodies.iter_mut().enumerate() {
            if self.fixed.contains(&i) {
                continue;
            }
            let u = &next[6 * i..6 * i + 6];
            b.velocity = Vec3::new(u[0], u[1], u[2]);
            b.angular_velocity = Vec3::new(u[3], u[4], u[5]);
            b.position += h * b.velocity;
            b.rotation = b.rotation * Quat::from_rotation_vector(h * b.angular_velocity)?;
            if !b.position.is_finite() || !b.rotation.is_finite() {
                return None;
            }
        }
        if self.projected && !multipliers.is_empty() {
            self.project_positions(&mut bodies, h, assembly.as_deref(), &multipliers)?;
        }
        if let Some(state) = assembly.as_mut() {
            state.advance(&bodies, h, &multipliers)?;
            multipliers.truncate(lock_count);
        }
        self.assembly = assembly;
        self.bodies = bodies;
        self.multipliers = multipliers;
        self.model.commit(pending);
        self.yaml_loads.commit();
        self.time += h;
        Some(loads)
    }
}
