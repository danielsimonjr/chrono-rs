//! Section queries of the ANCF elements with compact shape functions: the dimensions, the nodal masses, and the frame,
//! displacement, strain and force queries that Chrono uses for plots (`EvaluateSectionFrame`,
//! `EvaluateSectionDisplacement`, `EvaluateSectionStrain`, `EvaluateSectionForceTorque`; the brick 3843 names the first
//! two `EvaluateElementFrame` and `EvaluateElementDisplacement`).

use super::{Error, Solid};
use crate::basis::Basis3;
use crate::math::{Quat, Vec3};

/// The frame of a section: the X axis along the position gradient `dx`, the Y axis towards the gradient `dy` made
/// orthogonal to it (`ChMatrix33::SetFromAxisX`). Only the directions of the gradients matter. Refuses a zero gradient.
pub(crate) fn gradient_frame(dx: [f64; 3], dy: [f64; 3]) -> Result<Quat, Error> {
    let [x, y] = [dx, dy].map(|[a, b, c]| Vec3::new(a, b, c));
    let area = x.cross(y).norm_squared();
    if !area.is_finite() || area == 0. {
        return Err(Error::Degenerate);
    }
    Basis3::from_axis_x(x, Some(y))
        .map(Basis3::quaternion)
        .ok_or(Error::Degenerate)
}

/// The displacement in m and the rotation vector in rad, both in global axes, that take the section frame `from` to `to`.
pub(crate) fn frame_displacement(
    from: ([f64; 3], Quat),
    to: ([f64; 3], Quat),
) -> Result<[[f64; 3]; 2], Error> {
    // Of the two quaternions of the rotation, take the one with an angle of at most pi.
    let mut q = to.1 * from.1.conjugate();
    if q.w < 0. {
        q = Quat {
            w: -q.w,
            x: -q.x,
            y: -q.y,
            z: -q.z,
        };
    }
    let r = q.rotation_vector().ok_or(Error::NumericalFailure)?;
    Ok([
        std::array::from_fn(|c| to.0[c] - from.0[c]),
        [r.x, r.y, r.z],
    ])
}

impl Solid {
    /// Set the lengths in m along `xi` and `eta` of an element whose shape functions do not use them: the length of the
    /// beam 3333 and both lengths of the shell 3833 (`SetDimensions`). They are zero until this call, as in Chrono, and
    /// only the getters return them. Refuses a length that the element was made with, and a length that is not finite and
    /// positive.
    pub fn with_lengths(mut self, lengths: &[f64]) -> Result<Self, Error> {
        let free = self.dimensions.iter().take_while(|d| **d == 0.).count();
        if lengths.len() != free || !lengths.iter().all(|l| l.is_finite() && *l > 0.) {
            return Err(Error::InvalidGeometry);
        }
        self.dimensions[..free].copy_from_slice(lengths);
        Ok(self)
    }

    pub(crate) fn with_dimensions(mut self, dimensions: [f64; 3]) -> Self {
        self.dimensions = dimensions;
        self
    }

    /// The three element dimensions in m: `GetLengthX`, then `GetLengthY` or `GetThicknessY`, then `GetLengthZ` or
    /// `GetThicknessZ`.
    pub fn dimensions(&self) -> [f64; 3] {
        self.dimensions
    }

    /// Return the results of the compiled section displacement in place of the documented ones, see
    /// [`Solid::section_displacement`].
    pub fn with_compiled_quirks(mut self, on: bool) -> Self {
        self.compiled_quirks = on;
        self
    }

    /// The mass in kg that `ComputeNodalMass` adds to each node: the row sum of the mass matrix over the position shape
    /// functions. It can be negative for the corner nodes of the shell 3833.
    pub fn nodal_masses(&self) -> Vec<f64> {
        let shapes = self.kit.shape_count();
        let per_node = shapes / self.kit.nodes();
        (0..shapes)
            .step_by(per_node)
            .map(|i| {
                (0..shapes)
                    .step_by(per_node)
                    .map(|j| self.mass[i * shapes + j])
                    .sum()
            })
            .collect()
    }

    /// The position in m and the orientation of the section at the normalised `point` for the coordinates `x`
    /// (`EvaluateSectionFrame`, `EvaluateElementFrame`). The X axis is the gradient along `xi`; the Y axis follows the
    /// gradient along `eta`. A beam uses `(xi, 0, 0)` and a shell `(xi, eta, 0)`.
    pub fn section_frame(&self, x: &[f64], point: [f64; 3]) -> Result<([f64; 3], Quat), Error> {
        let [xi, eta, zeta] = point;
        let position = self.point(x, xi, eta, zeta)?;
        let sh = self.kit.shape(xi, eta, zeta, self.whole);
        let gradient = |k: usize| -> [f64; 3] {
            std::array::from_fn(|c| (0..sh.d.len()).map(|i| x[3 * i + c] * sh.d[i][k]).sum())
        };
        let rotation = gradient_frame(gradient(0), gradient(1))?;
        if !position.iter().all(|v| v.is_finite()) {
            return Err(Error::NumericalFailure);
        }
        Ok((position, rotation))
    }

    /// The displacement in m and the rotation vector in rad of the section at the normalised `point`
    /// (`EvaluateSectionDisplacement`, `EvaluateElementDisplacement`), both in global axes and measured from the
    /// reference coordinates. `incoming` holds the values of the two output arguments before the call: the compiled
    /// bodies are empty, so [`Solid::with_compiled_quirks`] returns them unchanged.
    pub fn section_displacement(
        &self,
        x: &[f64],
        point: [f64; 3],
        incoming: [[f64; 3]; 2],
    ) -> Result<[[f64; 3]; 2], Error> {
        if self.compiled_quirks {
            self.point(x, point[0], point[1], point[2])?;
            return Ok(incoming);
        }
        let to = self.section_frame(x, point)?;
        let from = self.section_frame(self.ebar0.as_flattened(), point)?;
        frame_displacement(from, to)
    }

    /// `EvaluateSectionStrain` of the beams 3243 and 3333: Chrono documents a dummy, because the axial and bending strain
    /// of a section have no meaning in a continuum element, and leaves the output argument `strain` as it is. Use
    /// [`Solid::green_lagrange`] for the strain of a point.
    pub fn section_strain(&self, strain: [f64; 3]) -> [f64; 3] {
        strain
    }

    /// `EvaluateSectionForceTorque` of the beams 3243 and 3333, a documented dummy as [`Solid::section_strain`]: the output
    /// arguments stay as they are. Use [`Solid::pk2_stress`] for the stress of a point.
    pub fn section_force_torque(&self, force: [f64; 3], torque: [f64; 3]) -> [[f64; 3]; 2] {
        [force, torque]
    }
}
