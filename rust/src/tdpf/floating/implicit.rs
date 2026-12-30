//! Rigid TDPF adapter for the shared implicit Euler Newton loop. Positions here
//! are increments from the accepted pose. Euler always forms x0 + h v_trial,
//! including a single local quaternion exponential for each trial.
use super::{
    constraints, solve_saddle, BodyForce, FloatingAssembly, FloatingBody, FloatingSystem, Quat,
    Vec3,
};
use crate::linear::LinearError;
use crate::timestepper::{Correction, ImplicitControls, Integrable, Timestepper, TimestepperKind};

struct Trial {
    bodies: Vec<FloatingBody>,
    assembly: Option<Box<FloatingAssembly>>,
    mass: Vec<f64>,
    force: Vec<f64>,
    rows: Vec<Vec<f64>>,
    negative_gaps: Vec<f64>,
}

struct RigidStep<'a> {
    source: &'a FloatingSystem,
    loads: &'a [BodyForce],
    h: f64,
    constraints: usize,
    locks: usize,
    lock_mask: Vec<Vec<f64>>,
    trial: Option<Trial>,
}

impl FloatingSystem {
    pub(super) fn step_implicit(
        &mut self,
        h: f64,
        loads: &[BodyForce],
        controls: ImplicitControls,
    ) -> Option<()> {
        let (mut rows, mut gaps) = constraints::rows(&self.links, &self.bodies, 1., f64::INFINITY)?;
        let locks = rows.len();
        if let Some(state) = self.assembly.as_deref() {
            state
                .clone()
                .projection_rows(6 * self.bodies.len(), &mut rows, &mut gaps)?;
        }
        let step = RigidStep {
            source: self,
            loads,
            h,
            constraints: rows.len(),
            locks,
            lock_mask: Vec::new(),
            trial: None,
        };
        let mut method = Timestepper::new(TimestepperKind::EulerImplicit, step).ok()?;
        method.set_controls(controls).ok()?;
        method.advance(h).ok()?;
        let mut lambda = method.lagrange_multipliers().to_vec();
        let Trial {
            bodies,
            mut assembly,
            ..
        } = method.into_integrable().trial?;
        // Reactions, angle history and controller state belong only to the
        // accepted step. Even reaction recovery may reject the final state.
        if let Some(state) = &mut assembly {
            state.finish_trial(&lambda)?;
        }
        lambda.truncate(locks);
        self.multipliers = lambda;
        self.assembly = assembly;
        self.bodies = bodies;
        Some(())
    }
}

impl RigidStep<'_> {
    fn evaluate(&self, x: &[f64], v: &[f64], time: f64) -> Option<Trial> {
        let s = self.source;
        let mut bodies = s.bodies.clone();
        for (i, b) in bodies.iter_mut().enumerate() {
            if s.fixed.contains(&i) {
                continue;
            }
            let j = 6 * i;
            b.position += Vec3::new(x[j], x[j + 1], x[j + 2]);
            b.rotation =
                b.rotation * Quat::from_rotation_vector(Vec3::new(x[j + 3], x[j + 4], x[j + 5]))?;
            b.velocity = Vec3::new(v[j], v[j + 1], v[j + 2]);
            b.angular_velocity = Vec3::new(v[j + 3], v[j + 4], v[j + 5]);
            if !b.position.is_finite() || !b.rotation.is_finite() {
                return None;
            }
        }
        let mut poses = s.wet_poses(&bodies);
        for &i in &s.fixed {
            poses[i].angular_velocity = Vec3::ZERO;
        }
        let mut mass = s.mass_matrix_at(&poses);
        let (mut force, mut applied) = s.forces(&bodies, &poses, self.loads, time, 1.)?;
        let (mut rows, mut negative_gaps) =
            constraints::rows(&s.links, &bodies, 1., f64::INFINITY)?;
        let mut assembly = s.assembly.clone();
        let mut speeds = Vec::new();
        let n = 6 * bodies.len();
        if let Some(state) = &mut assembly {
            speeds = state.scatter_implicit(&bodies, time - s.time, &v[n..])?;
            state.apply_forces(&mut applied)?;
            state.append_rows(n, None, &mut rows, &mut negative_gaps)?;
        }
        if rows.len() != self.constraints {
            return None;
        }
        for (f, extra) in force.iter_mut().zip(applied) {
            *f += extra;
        }
        s.hold_fixed(&mut mass, &mut force, &mut rows);
        force.extend(speeds);
        if !force
            .iter()
            .chain(&mass)
            .chain(&negative_gaps)
            .all(|x| x.is_finite())
        {
            return None;
        }
        Some(Trial {
            bodies,
            assembly,
            mass,
            force,
            rows,
            negative_gaps,
        })
    }
}

impl Integrable for RigidStep<'_> {
    fn num_positions(&self) -> usize {
        self.num_velocities()
    }
    fn num_velocities(&self) -> usize {
        6 * self.source.bodies.len()
            + self
                .source
                .assembly
                .as_deref()
                .map_or(0, FloatingAssembly::speed_count)
    }
    fn num_constraints(&self) -> usize {
        self.constraints
    }

    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        x.fill(0.);
        v.fill(0.);
        for (i, b) in self.source.bodies.iter().enumerate() {
            if !self.source.fixed.contains(&i) {
                let u = b.velocity;
                let w = b.angular_velocity;
                v[6 * i..6 * i + 6].copy_from_slice(&[u.x, u.y, u.z, w.x, w.y, w.z]);
            }
        }
        self.source.time
    }
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, _full: bool) {
        self.trial = self.evaluate(x, v, time);
    }
    // The rigid wrapper exchanges velocities and poses, with no acceleration history.
    fn state_gather_acceleration(&self, a: &mut [f64]) {
        a.fill(0.);
    }
    fn state_scatter_acceleration(&mut self, _a: &[f64]) {}

    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        let Some(t) = &self.trial else {
            // A rejected trial cannot satisfy the convergence test.
            r.fill(f64::INFINITY);
            return;
        };
        for (out, f) in r.iter_mut().zip(&t.force) {
            *out += c * f;
        }
    }
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        if let Some(t) = &self.trial {
            let n = 6 * t.bodies.len();
            for (out, row) in r[..n].iter_mut().zip(t.mass.chunks_exact(n)) {
                *out += c * row.iter().zip(w).map(|(m, x)| m * x).sum::<f64>();
            }
            for (out, x) in r[n..].iter_mut().zip(&w[n..]) {
                *out += c * x;
            }
        }
    }
    fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        if let Some(t) = &self.trial {
            // ChLinkLock::IntLoadResidual_CqL reads the mask from the last
            // correction. Rods and motors update their rows on every scatter.
            let rows = self.lock_mask.iter().chain(&t.rows[self.lock_mask.len()..]);
            for (row, l) in rows.zip(l) {
                for (out, k) in r.iter_mut().zip(row) {
                    *out += c * k * l;
                }
            }
        }
    }
    fn load_constraint_c(&self, qc: &mut [f64], c: f64, _cv: f64, _clamp: Option<f64>) {
        if let Some(t) = &self.trial {
            for (out, gap) in qc.iter_mut().zip(&t.negative_gaps) {
                *out -= c * gap;
            }
        }
    }
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        let err = LinearError::NumericalBreakdown;
        let t = self.trial.as_mut().ok_or(err)?;
        self.lock_mask = t.rows[..self.locks].to_vec();
        // Only the correction matrix contains h R + h² K. The residual uses
        // physical and added mass alone. Each correction follows a fresh scatter.
        if let Some(state) = &t.assembly {
            state
                .add_bushing_blocks(self.h, 6 * t.bodies.len(), &mut t.mass)
                .ok_or(err)?;
        }
        let target = system.constraints.iter().map(|x| -x).collect::<Vec<_>>();
        let n = 6 * t.bodies.len();
        let (du, impulse) =
            solve_saddle(&t.mass, &system.residual[..n], &t.rows, &target).ok_or(err)?;
        dv[..n].copy_from_slice(&du);
        dv[n..].copy_from_slice(&system.residual[n..]);
        for (out, x) in l.iter_mut().zip(impulse) {
            *out = -x;
        }
        Ok(())
    }
}
