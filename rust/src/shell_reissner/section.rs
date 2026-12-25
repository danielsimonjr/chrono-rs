//! Queries of [`Element`] at a point of the middle surface, for plots and nodal output, and its neutral state.
use super::{
    interp, mul, orientation, rotutils, tangent_frame, transpose, xi_ip, Element, Error, Matrix3,
    Node, Orientation, EYE3, XI_NODE,
};
use crate::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix,
};

/// The section at one point of the middle surface, in world axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    /// `EvaluateSectionPoint`: the position in m.
    pub point: Vec3,
    /// The rotation of `EvaluateSectionFrame`: X along the first surface direction and Z along the director.
    pub rotation: Quat,
    /// The displacement of `EvaluateSectionDisplacement` from the reference state in m.
    pub displacement: Vec3,
    /// The rotation vector of `EvaluateSectionDisplacement` from the reference state in rad, of length pi at most.
    pub rotation_vector: Vec3,
    /// `EvaluateSectionVelNorm`: the velocity in m/s.
    pub velocity: Vec3,
}

fn quaternion(m: Matrix3) -> Result<Quat, Error> {
    Matrix(m).quaternion().ok_or(Error::NumericalFailure)
}

fn finite(points: [Vec3; 4]) -> Result<[Vec3; 4], Error> {
    points
        .iter()
        .all(|p| p.is_finite())
        .then_some(points)
        .ok_or(Error::NumericalFailure)
}

impl Element {
    fn nodal_frames(&self, nodes: &[Node; 4]) -> Orientation {
        orientation(nodes, &self.i_ta, &[EYE3; 4], &[EYE3; 4])
    }

    /// `GetAvgRot`: the rotation of the average of the four nodal frames.
    pub fn average_rotation(&self, nodes: &[Node; 4]) -> Result<Quat, Error> {
        Self::check(nodes)?;
        quaternion(self.nodal_frames(nodes).t_overline)
    }

    /// `EvaluateGP`: the positions of the four Gauss points in m.
    pub fn gauss_points(&self, nodes: &[Node; 4]) -> Result<[Vec3; 4], Error> {
        Self::check(nodes)?;
        let x = nodes.map(|n| n.position);
        finite(xi_ip().map(|xi| interp(&x, xi)))
    }

    /// `EvaluatePT`: the surface at the parameters of the nodes A, B, C, D, which are the node positions in m.
    pub fn node_points(&self, nodes: &[Node; 4]) -> Result<[Vec3; 4], Error> {
        Self::check(nodes)?;
        let x = nodes.map(|n| n.position);
        finite(XI_NODE.map(|xi| interp(&x, xi)))
    }

    /// The section at `(u, v)`, each in -1..1. Its rotation is the frame that the element interpolates from the nodal
    /// rotations for its strains, so a Gauss point has the compiled `T_i`.
    ///
    /// The compiled class returns the identity as the rotation of the frame, the absolute position as the displacement
    /// and a zero rotation vector (ChElementShellReissner4.cpp:1106, :1116), and adds the velocity to the value that its
    /// output argument had (:1173). `compiled_quirks` holds that value in m/s and selects these results.
    pub fn section(
        &self,
        nodes: &[Node; 4],
        u: f64,
        v: f64,
        compiled_quirks: Option<Vec3>,
    ) -> Result<Section, Error> {
        Self::check(nodes)?;
        if !(u.abs() <= 1. && v.abs() <= 1.) || compiled_quirks.is_some_and(|x| !x.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let xi = [u, v];
        let x = nodes.map(|n| n.position);
        let x0 = self.reference.map(|n| n.position);
        let point = interp(&x, xi);
        let velocity = interp(&nodes.map(|n| n.velocity), xi);
        let out = if let Some(incoming) = compiled_quirks {
            Section {
                point,
                rotation: Quat::IDENTITY,
                displacement: point,
                rotation_vector: Vec3::ZERO,
                velocity: incoming + velocity,
            }
        } else {
            // The frame before the constant turn to the surface tangents of the reference.
            let field = |o: &Orientation| mul(&o.t_overline, &rotutils::rot(interp(&o.phi_n, xi)));
            let start = tangent_frame(&x0, xi);
            let turn = mul(
                &transpose(&field(&self.nodal_frames(&self.reference))),
                &start,
            );
            let now = mul(&field(&self.nodal_frames(nodes)), &turn);
            let change = quaternion(mul(&now, &transpose(&start)))?;
            let change = if change.w < 0. {
                Quat::new(-change.w, -change.x, -change.y, -change.z)
            } else {
                change
            };
            Section {
                point,
                rotation: quaternion(now)?,
                displacement: point - interp(&x0, xi),
                rotation_vector: change.rotation_vector().ok_or(Error::NumericalFailure)?,
                velocity,
            }
        };
        [out.point, out.displacement, out.velocity]
            .iter()
            .all(|p| p.is_finite())
            .then_some(out)
            .ok_or(Error::NumericalFailure)
    }

    /// `SetAsNeutral`: the given state becomes the state of zero strain. On error the element is unchanged.
    ///
    /// The compiled method writes the reference poses of the nodes, which the element never reads, and `SetupInitial`
    /// writes them again (ChElementShellReissner4.cpp:404, :422): the forces of an element in use stay as they were.
    /// `compiled_quirks` keeps the element so.
    pub fn set_as_neutral(
        &mut self,
        nodes: &[Node; 4],
        compiled_quirks: bool,
    ) -> Result<(), Error> {
        Self::check(nodes)?;
        if !compiled_quirks {
            *self = Self::new(nodes, self.layers.clone(), Some(self.z[0]))?;
        }
        Ok(())
    }

    /// The state of zero strain.
    pub fn reference(&self) -> &[Node; 4] {
        &self.reference
    }
}
