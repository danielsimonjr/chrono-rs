// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Section queries of one ChElementBeamIGA span at an abscissa `eta` in `[-1, 1]`.
use super::{apply, weighted, Iga, Node, Sample};
use crate::math::{Frame, Quat, Vec3};

impl Iga {
    fn parameter(&self, eta: f64) -> Option<f64> {
        let [a, b] = self.basis.domain();
        (-1. ..=1.)
            .contains(&eta)
            .then_some(a + 0.5 * (eta + 1.) * (b - a))
    }

    fn check(&self, nodes: &[Node]) -> Option<()> {
        if nodes.len() != self.reference.len() {
            return None;
        }
        Self::validate(nodes)
    }

    /// Position and rotation of the section (`EvaluateSectionFrame`). Chrono normalizes a weighted quaternion sum here,
    /// unlike its angle-axis interpolation when computing section strains.
    pub fn section_frame(&self, nodes: &[Node], eta: f64) -> Option<Frame> {
        self.check(nodes)?;
        let (_, weights) = self.basis.evaluate(self.parameter(eta)?, 0)?;
        let position = weighted(nodes, &weights[0], |n| n.frame.position);
        let mut q = Quat::new(0., 0., 0., 0.);
        for (node, &w) in nodes.iter().zip(&weights[0]) {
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

    /// Displacement in m and rotation vector in rad of the section from the reference configuration, both in world
    /// axes (`EvaluateSectionDisplacement`, "not corotated"): the change of [`Self::section_frame`]. The compiled body is
    /// empty ("To be completed"); see [`Self::compiled_section`].
    pub fn section_displacement(&self, nodes: &[Node], eta: f64) -> Option<[Vec3; 2]> {
        let (now, start) = (
            self.section_frame(nodes, eta)?,
            self.section_frame(&self.reference, eta)?,
        );
        let (angle, axis) = (now.rotation * start.rotation.conjugate()).angle_axis()?;
        let out = [now.position - start.position, axis * angle];
        out.into_iter().all(Vec3::is_finite).then_some(out)
    }

    /// The compiled `EvaluateSectionDisplacement`, `EvaluateSectionForceTorque` and `EvaluateSectionStrain`, whose empty
    /// bodies leave the output arguments `incoming` unchanged.
    pub fn compiled_section<T>(&self, nodes: &[Node], eta: f64, incoming: T) -> Option<T> {
        self.check(nodes)?;
        self.parameter(eta)?;
        Some(incoming)
    }

    /// The six strains of the section, measured from the reference configuration as at the Gauss points
    /// ([`super::Point::strain`]): extension, shear Y and Z, twist, curvature Y and Z, in section axes.
    pub fn section_deformation(&self, nodes: &[Node], eta: f64) -> Option<[f64; 6]> {
        self.check(nodes)?;
        let (_, rows) = self.basis.evaluate(self.parameter(eta)?, 1)?;
        let sample = Sample::new(rows, &self.reference, 0.)?;
        let raw = sample.geometry(nodes, nodes[0].frame.rotation)?.2;
        Some(std::array::from_fn(|i| raw[i] - sample.reference[i]))
    }

    /// Axial and bending strain of the section (`EvaluateSectionStrain`): the extension, then the curvatures about Y and
    /// Z in 1/m. The compiled body is empty; see [`Self::compiled_section`].
    pub fn section_strain(&self, nodes: &[Node], eta: f64) -> Option<Vec3> {
        let [x, _, _, _, y, z] = self.section_deformation(nodes, eta)?;
        Some(Vec3::new(x, y, z))
    }

    /// Elastic force in N and torque in N m of the section in its axes (`EvaluateSectionForceTorque`), without damping.
    /// The compiled body is empty; see [`Self::compiled_section`]. A span with a plasticity law has its material
    /// state at the Gauss points only ([`super::Response::points`]): the result is then `None`.
    pub fn section_force_torque(&self, nodes: &[Node], eta: f64) -> Option<[Vec3; 2]> {
        if self.options.plasticity.is_some() {
            return None;
        }
        let strain = self.section_deformation(nodes, eta)?;
        let [a, b, c, d, e, f] = apply(self.section.stiffness(), strain)?;
        Some([Vec3::new(a, b, c), Vec3::new(d, e, f)])
    }
}
