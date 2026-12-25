// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Settings and queries of one member that ChElementBeam and ChElementBeamEuler declare: the imposed rotation of
//! the element axes, the rest length, the section, the strain of a section and the load of a volume.

use super::{positive, GenericSection, Load, Motion, Operators, Quat, Vec3};

impl Motion {
    /// The section of a member (`GetSection`): rigidities, offsets, mass per unit length (`GetDensity`, in kg/m) and
    /// Rayleigh coefficients. A homogeneous section is given by the rigidities that follow from its shape.
    pub fn member_section(&self, element: usize) -> Option<&GenericSection> {
        Some(&self.elements.get(element)?.section)
    }

    /// Rest length of a member in m (`GetRestLength`).
    pub fn rest_length(&self, element: usize) -> Option<f64> {
        Some(self.elements.get(element)?.length)
    }

    /// Set the rest length of a member in m (`SetRestLength`), for example for a beam that is compressed when it is
    /// built. The stiffness and the mass follow from the new length, and the displacements are measured from an
    /// element of that length, so the axial force is `E A (chord - length) / length`.
    ///
    /// The compiled class changes its length only: the stiffness matrices and the reference positions keep the values
    /// of `SetupInitial`, so there is no force from the changed length, while the lumped mass, the shape functions and
    /// the recovered section forces use it. `compiled_quirks` selects that result.
    ///
    /// Returns false for an unknown member, a length that is not positive and finite, or a length for which the element
    /// matrices overflow. The motion is then unchanged. The clamp reactions keep the values of the last step.
    pub fn set_rest_length(&mut self, element: usize, length: f64, compiled_quirks: bool) -> bool {
        let Some(e) = self.elements.get(element) else {
            return false;
        };
        if !positive(length) {
            return false;
        }
        let Some(next) = Operators::new(&e.section, length) else {
            return false;
        };
        let mut e = e.clone();
        e.length = length;
        e.mass = next.mass;
        if !compiled_quirks {
            e.k = next.k;
            e.geometric = next.geometric;
            e.rest[1] = e.rest[0] + length * Vec3::X;
        }
        self.replace(element, e)
    }

    /// Impose the rotation of the axes of a member (`SetImposedRotation`), or compute the axes from the nodes again
    /// with `None` (`ClearImposedRotation`). The rotation is a world rotation of the axes that the member had
    /// before a rotation was imposed on it. The member then responds linearly to the displacements of its nodes from
    /// the turned element. The section forces stay in the axes computed from the nodes.
    ///
    /// The internal loads are refreshed at once, where the compiled class waits for the next update. Returns false for
    /// an unknown member or a quaternion that is not finite and of unit length; the motion is then unchanged.
    pub fn set_imposed_rotation(&mut self, element: usize, rotation: Option<Quat>) -> bool {
        let Some(e) = self.elements.get(element) else {
            return false;
        };
        let mut e = e.clone();
        e.imposed = match rotation {
            Some(q) if !q.is_finite() || (q.norm() - 1.).abs() > 1e-10 => return false,
            Some(q) => {
                let free = e
                    .imposed
                    .map_or(self.responses[element].nodal, |[_, free]| free);
                Some([q, free])
            }
            None => None,
        };
        self.replace(element, e)
    }

    /// The imposed rotation of a member, if there is one.
    pub fn imposed_rotation(&self, element: usize) -> Option<Quat> {
        Some(self.elements.get(element)?.imposed?[0])
    }

    /// Put the nodes at the given world positions, orientations, velocities and local angular velocities, and
    /// refresh the element axes and the internal loads (`ChNodeFEAxyzrot::SetPos`, `SetRot`, `SetPosDt`,
    /// `SetAngVelLocal` and `ChElementBeamEuler::Update`). Accelerations and clamp reactions become zero; the time and
    /// the bushing histories are kept. Clamped nodes move too.
    ///
    /// Returns false, with the motion unchanged, for another number of nodes, a value that is not finite, a quaternion
    /// whose length is not 1, a pose without element axes, or an assembly with hinges, whose angles count from the
    /// assembled pose.
    pub fn set_nodes(&mut self, nodes: &[(crate::math::Frame, Vec3, Vec3)]) -> bool {
        if nodes.len() != self.nodes.len()
            || !self.hinges.is_empty()
            || !nodes.iter().all(|(f, v, w)| {
                f.position.is_finite()
                    && f.rotation.is_finite()
                    && (f.rotation.norm() - 1.).abs() <= 1e-10
                    && v.is_finite()
                    && w.is_finite()
            })
        {
            return false;
        }
        let states: Vec<_> = nodes
            .iter()
            .map(|&(f, velocity, spin)| super::State {
                position: f.position,
                rotation: f.rotation,
                velocity,
                spin,
                reaction: Load::default(),
            })
            .collect();
        let Some(responses) = self
            .elements
            .iter()
            .map(|e| e.response(&states))
            .collect::<Option<_>>()
        else {
            return false;
        };
        self.nodes = states;
        self.responses = responses;
        self.accel.fill((Vec3::ZERO, Vec3::ZERO));
        true
    }

    fn replace(&mut self, element: usize, e: super::Element) -> bool {
        let Some(response) = e.response(&self.nodes) else {
            return false;
        };
        self.elements[element] = e;
        self.responses[element] = response;
        true
    }

    /// Axial and bending strain of the section at `eta` in `[-1, 1]` (`EvaluateSectionStrain`): the extension at the
    /// elastic center, then the curvatures in 1/m about the principal axes Y and Z of the section. They are the strains
    /// behind the section forces: the axial force is `E A` times the first one. The compiled body is empty; see
    /// [`Self::compiled_section_strain`].
    pub fn section_strain(&self, element: usize, eta: f64) -> Option<Vec3> {
        let e = self.elements.get(element)?;
        if !(-1.0..=1.).contains(&eta) {
            return None;
        }
        let d = e
            .section
            .deformation(e.length, eta, self.responses[element].displacement);
        let strain = Vec3::new(d.extension, d.curvature.y, d.curvature.z);
        strain.is_finite().then_some(strain)
    }

    /// The compiled `EvaluateSectionStrain`, which leaves its output argument `incoming` unchanged ("To be completed").
    pub fn compiled_section_strain(
        &self,
        element: usize,
        eta: f64,
        incoming: Vec3,
    ) -> Option<Vec3> {
        self.elements.get(element)?;
        (-1.0..=1.).contains(&eta).then_some(incoming)
    }

    /// `ComputeNF` of a volume: the loads at the two nodes for a wrench at `uvw`, each in `[-1, 1]`, and the Jacobian
    /// `L / 8` in m. The loads depend on `u` only, as for the line load of [`Self::point_load`], whose Jacobian is `L / 2`.
    pub fn volume_load(
        &self,
        element: usize,
        [u, v, w]: [f64; 3],
        load: Load,
    ) -> Option<([Load; 2], f64)> {
        if ![v, w].iter().all(|x| (-1.0..=1.).contains(x)) {
            return None;
        }
        let ends = self.point_load(element, u, load)?;
        Some((ends, self.rest_length(element)? / 2. / 4.))
    }
}
