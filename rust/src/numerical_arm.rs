//! Numerical serial robot kinematics following IndustrialKinematicsNdofNumerical.
use crate::{
    linear::{LinearError, SparseQr},
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::{PI, TAU};
use LinearError::{InvalidInput, NoConvergence, NumericalBreakdown};

/// Newton controls. Positive substeps enable a second attempt along an
/// interpolated path from the initial tool pose to the requested pose.
#[derive(Clone, Copy, Debug)]
pub struct IkOptions {
    /// Maximum norm of the translation error and quaternion vector part.
    pub tolerance: f64,
    /// Corrections allowed per target.
    pub max_iterations: usize,
    /// Number of fallback targets, or zero to disable.
    pub substeps: usize,
}

impl Default for IkOptions {
    fn default() -> Self {
        Self {
            tolerance: 1e-6,
            max_iterations: 10,
            substeps: 0,
        }
    }
}

/// Revolute chain specified by the absolute home frames of its joints and tool.
#[derive(Clone, Debug)]
pub struct NumericalArm {
    base: Frame,
    links: Vec<Frame>,
}

fn checked(p: Frame) -> Result<Frame, LinearError> {
    if !p.position.is_finite() || !p.rotation.norm().is_normal() {
        return Err(InvalidInput);
    }
    Ok(Frame::new(p.position, p.rotation))
}

impl NumericalArm {
    /// The first frame is the base, the last is the tool. Each rotation
    /// acts about its parent frame's local Z before the fixed link transform.
    pub fn new(frames: &[Frame]) -> Result<Self, LinearError> {
        if !(2..=65).contains(&frames.len()) {
            return Err(InvalidInput);
        }
        let base = checked(frames[0])?;
        let mut parent = base;
        let mut links = Vec::with_capacity(frames.len() - 1);
        for &frame in &frames[1..] {
            let next = checked(frame)?;
            let local = Frame::new(
                parent.inverse_transform_point(next.position),
                parent.rotation.conjugate() * next.rotation,
            );
            links.push(checked(local)?);
            parent = next;
        }
        Ok(Self { base, links })
    }

    pub fn dof(&self) -> usize {
        self.links.len()
    }

    /// Evaluate the pose after `link` joints, with zero returning the base.
    pub fn forward_to(&self, q: &[f64], link: usize) -> Result<Frame, LinearError> {
        if q.len() != self.dof() || link > q.len() || !q.iter().all(|a| a.is_finite()) {
            return Err(InvalidInput);
        }
        let mut pose = self.base;
        for (&angle, &offset) in q.iter().zip(&self.links).take(link) {
            let turn = Frame {
                position: Vec3::ZERO,
                rotation: Quat::from_axis_angle(Vec3::Z, angle),
            };
            pose = pose * (turn * offset);
        }
        if !pose.position.is_finite() {
            return Err(NumericalBreakdown);
        }
        Ok(pose)
    }

    /// Tool frame at joint angles in radians.
    pub fn forward(&self, q: &[f64]) -> Result<Frame, LinearError> {
        self.forward_to(q, self.dof())
    }

    fn residual(&self, q: &[f64], target: Frame) -> Result<[f64; 6], LinearError> {
        let pose = self.forward(q)?;
        let t = pose.position - target.position;
        let v = (pose.rotation.conjugate() * target.rotation).vector();
        if !t.is_finite() {
            return Err(NumericalBreakdown);
        }
        Ok([t.x, t.y, t.z, v.x, v.y, v.z])
    }

    fn solve(&self, target: Frame, q: &mut [f64], options: IkOptions) -> Result<(), LinearError> {
        const H: f64 = 1e-7;
        // Eigen's unpivoted HouseholderQR sets the trailing unknowns to
        // zero for a wide Jacobian. Retain their incoming joint angles.
        let cols = q.len().min(6);
        for step in 0..=options.max_iterations {
            let residual = self.residual(q, target)?;
            if residual
                .iter()
                .fold(0_f64, |s, &v| crate::math::hypot(s, v))
                <= options.tolerance
            {
                return Ok(());
            }
            if step == options.max_iterations {
                break;
            }
            let mut entries = Vec::with_capacity(cols * 6);
            for j in 0..cols {
                let original = q[j];
                q[j] += H;
                let perturbed = self.residual(q, target)?;
                q[j] = original;
                for (i, (new, old)) in perturbed.into_iter().zip(residual).enumerate() {
                    entries.push((i, j, (new - old) / H));
                }
            }
            let delta = SparseQr::from_triplets(6, cols, entries)?
                .solve(&residual)?
                .x;
            for (i, angle) in q.iter_mut().enumerate() {
                let w = (*angle - delta.get(i).copied().unwrap_or(0.) + PI) % TAU;
                *angle = if w < 0. { w + PI } else { w - PI };
            }
        }
        Err(NoConvergence)
    }

    /// Solve from the supplied seed with a forward-difference Jacobian.
    /// Uses at most 10,000 total correction attempts. Unlike Chrono's seed
    /// fallback, failure is explicit and the final correction is checked.
    /// Beyond six joints the leading six columns must have full rank.
    pub fn inverse(
        &self,
        target: Frame,
        initial: &[f64],
        options: IkOptions,
    ) -> Result<Vec<f64>, LinearError> {
        if !options.tolerance.is_finite()
            || options.tolerance <= 0.
            || options.max_iterations == 0
            || options
                .max_iterations
                .saturating_mul(options.substeps.saturating_add(1))
                > 10_000
        {
            return Err(InvalidInput);
        }
        let target = checked(target)?;
        let start = self.forward(initial)?;
        let mut q = initial.to_vec();
        match self.solve(target, &mut q, options) {
            Ok(()) => return Ok(q),
            Err(e) if options.substeps == 0 => return Err(e),
            Err(_) => q.copy_from_slice(initial),
        }
        // Chrono interpolates the relative rotation vector without flipping
        // the target quaternion to the shorter arc.
        let delta = start.rotation.conjugate() * target.rotation;
        let axis = delta.vector();
        let length = axis.norm();
        let angle = if length > 1e-15 {
            2. * length.atan2(delta.w)
        } else {
            2. * length
        };
        for i in 1..=options.substeps {
            let t = i as f64 / options.substeps as f64;
            let via = if i == options.substeps {
                target
            } else {
                Frame::new(
                    start.position * (1. - t) + target.position * t,
                    start.rotation * Quat::from_axis_angle(axis, angle * t),
                )
            };
            self.solve(via, &mut q, options)?;
        }
        Ok(q)
    }
}
