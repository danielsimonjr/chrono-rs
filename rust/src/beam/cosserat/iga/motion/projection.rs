// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChBuilderBeamIGA curve setup and ChElementBeamIGA::ComputeNF.
use super::{Basis, Frame, Load, Motion, Quat, Vec3};
use crate::{basis::Basis3, line_spline::LineBSpline};

/// Projection of a point wrench. The two Jacobians use the undeformed
/// centerline for integration in line or volume coordinates respectively.
#[derive(Clone, Debug)]
pub struct Projection {
    pub jacobian: f64,
    pub volume_jacobian: f64,
    /// Contributions in global control order, without Jacobian scaling.
    pub loads: Vec<Load>,
}

impl Motion {
    /// Build reference frames from open B-spline control positions.
    /// As in ChBuilderBeamIGA, orient control i by the curve tangent
    /// evaluated at i/(n-1), and the common Y direction suggestion.
    pub fn spline_frames(points: &[Vec3], basis: &Basis, up: Vec3) -> Option<Vec<Frame>> {
        let n = points.len();
        let p = basis.degree();
        if n > Self::MAX_NODES
            || !(1..=Self::MAX_DEGREE).contains(&p)
            || n <= p
            || basis.knots().len() != n + p + 1
        {
            return None;
        }
        let curve = LineBSpline::new(p, points.to_vec(), Some(basis.knots().to_vec()), false)?;
        points
            .iter()
            .enumerate()
            .map(|(i, &position)| {
                let tangent = curve.tangent(i as f64 / (n - 1) as f64)?;
                let rotation = Basis3::from_axis_x(tangent, Some(up))?.quaternion();
                Some(Frame { position, rotation })
            })
            .collect()
    }

    /// Absolute section frame at a local coordinate in `[-1,1]`.
    /// Chrono normalizes a weighted quaternion sum here, unlike its
    /// angle-axis interpolation when computing section strains.
    pub fn frame(&self, index: usize, eta: f64) -> Option<Frame> {
        if !(-1. ..=1.).contains(&eta) {
            return None;
        }
        let basis = self.spans.get(index)?.basis();
        let [a, b] = basis.domain();
        let (_, weights) = basis.evaluate(a + 0.5 * (eta + 1.) * (b - a), 0)?;
        let mut position = Vec3::ZERO;
        let mut q = Quat::new(0., 0., 0., 0.);
        for (node, &w) in self.nodes[index..].iter().zip(&weights[0]) {
            position += node.frame.position * w;
            let r = node.frame.rotation;
            q.w += w * r.w;
            q.x += w * r.x;
            q.y += w * r.y;
            q.z += w * r.z;
        }
        (position.is_finite() && q.is_finite()).then_some(Frame {
            position,
            rotation: q.normalized(),
        })
    }

    /// Map a point wrench to the control nodes of one span. Components
    /// are projected directly, without a torque frame transformation.
    pub fn point_load(&self, index: usize, eta: f64, load: Load) -> Option<Projection> {
        if !(-1. ..=1.).contains(&eta) || !load.force.is_finite() || !load.torque.is_finite() {
            return None;
        }
        let basis = self.spans.get(index)?.basis();
        let [a, b] = basis.domain();
        let half = 0.5 * (b - a);
        let (_, rows) = basis.evaluate(half * eta + 0.5 * (a + b), 1)?;
        let mut derivative = Vec3::ZERO;
        let mut loads = vec![Load::default(); self.nodes.len()];
        for (i, &weight) in rows[0].iter().enumerate() {
            derivative += self.reference[index + i] * rows[1][i];
            let force = load.force * weight;
            let torque = load.torque * weight;
            if !force.is_finite() || !torque.is_finite() {
                return None;
            }
            loads[index + i] = Load { force, torque };
        }
        let jacobian = half * derivative.norm();
        jacobian.is_finite().then_some(Projection {
            jacobian,
            volume_jacobian: jacobian * 0.25,
            loads,
        })
    }

    /// Equivalent control loads from a constant wrench per unit length.
    /// ChLoaderBeamWrenchDistributed uses one Gauss point at mid-span.
    pub fn distributed_load(&self, index: usize, density: Load) -> Option<Vec<Load>> {
        let mut projection = self.point_load(index, 0., density)?;
        for load in &mut projection.loads {
            load.force *= 2. * projection.jacobian;
            load.torque *= 2. * projection.jacobian;
            if !load.force.is_finite() || !load.torque.is_finite() {
                return None;
            }
        }
        Some(projection.loads)
    }
}
