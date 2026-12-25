//! `ChFfrfReduction::Build` and `BuildWithRotations` on a mesh (ChFfrfReduction.cpp:301): the checks of the source
//! model, its assembled mass and stiffness and its recovery data.
use super::{
    append_solid_recovery, fail, measured_limit, reference_length, scaled_rigid_basis, skew,
    BeamRecovery, Mat, Reduction, ReductionError, ReductionResult, Tetrahedron,
    MAX_FULL_COORDINATES,
};
use crate::{
    beam::euler::{Member, MemberSection, Motion},
    element_load::TETRA_FACE_NODES,
    ffrf::surface::SurfaceBuilder,
    hexa::{self, Material, FACE_NODES},
    math::{Frame, Quat, Vec3},
    tetra::Tetra,
    tetra10::{Corotational, Material as QuadraticMaterial},
};

/// A node of the source mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SourceNode {
    /// `GetX0`: the reference position and, for a node with rotations, the reference orientation.
    pub reference: Frame,
    /// `GetPos` and `GetRot`: the present pose, which has to be the reference one.
    pub pose: Frame,
    /// `ChNodeFEAxyzrot` with six coordinates instead of `ChNodeFEAxyz` with three.
    pub rotations: bool,
    /// `IsFixed`: a fixed node is refused.
    pub fixed: bool,
    /// `GetMass`: the mass of the node itself, without that of the elements.
    pub mass: f64,
    /// `GetInertia` in node axes; read for a node with rotations.
    pub inertia: [[f64; 3]; 3],
    /// `GetForce`: a force on a node that is not retained is refused.
    pub force: Vec3,
    /// `GetTorque`: a torque on internal rotations is refused.
    pub torque: Vec3,
}

impl SourceNode {
    /// `ChNodeFEAxyz` at rest at its reference position, without a mass.
    pub fn point(position: Vec3) -> Self {
        Self {
            rotations: false,
            ..Self::frame(Frame::new(position, Quat::IDENTITY))
        }
    }

    /// `ChNodeFEAxyzrot` at rest at its reference pose, without a mass.
    pub fn frame(pose: Frame) -> Self {
        Self {
            reference: pose,
            pose,
            rotations: true,
            fixed: false,
            mass: 0.,
            inertia: [[0.; 3]; 3],
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
        }
    }

    fn coordinates(&self) -> usize {
        if self.rotations {
            6
        } else {
            3
        }
    }
}

/// An element of the source mesh. Node indices refer to [`SourceMesh::nodes`].
#[derive(Clone, Debug)]
pub enum SourceElement {
    /// `ChElementTetraCorot_4` or `ChElementTetraCorot_10`, `ChElementHexaCorot_8` or `ChElementHexaCorot_20`, by the
    /// number of nodes. Linear tetrahedra add a [`super::SolidRecovery`].
    Solid { nodes: Vec<u32>, material: Material },
    /// Any other element with three coordinates per node, by its matrices at the reference position:
    /// `ComputeKRMmatricesGlobal` and `ComputeInternalForces` at rest.
    Operators {
        nodes: Vec<u32>,
        /// Row-major, three rows per node.
        stiffness: Vec<f64>,
        /// Row-major, three rows per node.
        mass: Vec<f64>,
        /// Three per node; a force that is not small against the stiffness is refused.
        force: Vec<f64>,
    },
    /// `ChElementBeamEuler` from `ChBuilderBeamEuler::BuildBeam` between two existing nodes.
    Beam {
        nodes: [u32; 2],
        /// The local Y axis lies in the plane of the beam and this vector.
        up: Vec3,
        section: MemberSection,
        /// The outline of [`BeamRecovery::section_shape`].
        section_shape: Vec<Vec<[f64; 2]>>,
    },
}

impl SourceElement {
    fn nodes(&self) -> &[u32] {
        match self {
            Self::Solid { nodes, .. } | Self::Operators { nodes, .. } => nodes,
            Self::Beam { nodes, .. } => nodes,
        }
    }
}

/// `ChMesh` as [`Reduction::build`] reads it, with what the system attaches to its nodes. The compiled function finds
/// the loads, contact surfaces and constraints in the system of the mesh; here the caller lists their nodes.
#[derive(Clone, Debug, Default)]
pub struct SourceMesh {
    pub nodes: Vec<SourceNode>,
    pub elements: Vec<SourceElement>,
    /// The nodes of each attached load. A load on internal coordinates is refused.
    pub loads: Vec<Vec<u32>>,
    /// The nodes of each contact surface. Contact on internal coordinates is refused.
    pub contacts: Vec<Vec<u32>>,
    /// The node coordinates (node, 0 to 2 or 0 to 5) of each constraint row. A row with an internal one is refused.
    pub constraints: Vec<Vec<(u32, u8)>>,
}

impl SourceMesh {
    /// Largest number of elements, loads, contact surfaces or constraint rows; a mesh within the coordinate limit of
    /// a reduction has far fewer.
    pub const MAX_ITEMS: usize = 4096;
    /// Largest number of node entries of all loads, of all contact surfaces or of all constraint rows, and of points
    /// of all section shapes.
    pub const MAX_ITEM_ENTRIES: usize = 1 << 16;

    fn is_small(&self) -> bool {
        fn fits<T>(items: &[Vec<T>]) -> bool {
            items.len() <= SourceMesh::MAX_ITEMS
                && items.iter().map(Vec::len).sum::<usize>() <= SourceMesh::MAX_ITEM_ENTRIES
        }
        let shapes = self.elements.iter().map(|e| match e {
            SourceElement::Beam { section_shape, .. } => {
                section_shape.len() + section_shape.iter().map(Vec::len).sum::<usize>()
            }
            _ => 0,
        });
        self.elements.len() <= Self::MAX_ITEMS
            && shapes.sum::<usize>() <= Self::MAX_ITEM_ENTRIES
            && fits(&self.loads)
            && fits(&self.contacts)
            && fits(&self.constraints)
    }
}

/// The matrices of one element in common axes with its reference forces.
struct Operators {
    stiffness: Mat,
    mass: Mat,
    force: Vec<f64>,
}

impl Operators {
    fn of(k: &[f64], m: Mat, n: usize) -> Option<Self> {
        Some(Self {
            stiffness: Mat::from_rows(n, n, k)?,
            mass: m,
            force: vec![0.; n],
        })
    }
}

/// The axes of a rotation as columns.
fn rotation_matrix(q: Quat) -> Mat {
    let mut r = Mat::zeros(3, 3);
    for (j, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
        let v = q.rotate(axis);
        r.set_col(j, &[v.x, v.y, v.z]);
    }
    r
}

fn lumped(n: usize, mass: f64) -> Mat {
    let mut m = Mat::zeros(n, n);
    (0..n).for_each(|i| m.set(i, i, mass));
    m
}

/// The matrices of a solid element, which is at its reference position. `None` for invalid ones.
fn solid(p: &[Vec3], material: Material, compiled_quirks: bool) -> Option<Operators> {
    let n = 3 * p.len();
    match p.len() {
        4 => {
            let p = p.try_into().ok()?;
            let t = Tetra::new(p, material.density, material.young, material.poisson).ok()?;
            Operators::of(t.stiffness().as_flattened(), lumped(n, t.nodal_mass()), n)
        }
        10 => {
            let law = QuadraticMaterial {
                young: material.young,
                poisson: material.poisson,
                density: material.density,
                rayleigh_alpha: 0.,
                rayleigh_beta: 0.,
            };
            let p: &[Vec3; 10] = p.try_into().ok()?;
            let t = Corotational::new(*p, law, compiled_quirks).ok()?;
            let m = t.krm(p, 0., 0., 1.).ok()?;
            Operators::of(&t.krm(p, 1., 0., 0.).ok()?, Mat::from_rows(n, n, &m)?, n)
        }
        _ => {
            let kind = if p.len() == 8 {
                hexa::Kind::Hexa8
            } else {
                hexa::Kind::Hexa20
            };
            let h = hexa::Element::new(kind, p, material, None).ok()?;
            Operators::of(h.stiffness(), lumped(n, h.lumped_node_mass()), n)
        }
    }
}

fn loaded(e: Vec3) -> bool {
    e != Vec3::ZERO
}

impl Reduction {
    /// `Build`: reduce a mesh with the translations of the boundary nodes retained, at least three that are not on one
    /// line. The elements are solids and other displacement elements, or Euler beams, whose rotations then all are
    /// internal. The other arguments are those of [`Self::build_from_matrices`]. `compiled_quirks` takes the compiled
    /// stiffness of quadratic tetrahedra ([`Corotational::new`]).
    pub fn build(
        mesh: &SourceMesh,
        boundary: &[u32],
        num_modes: u32,
        gravity_shapes: bool,
        compiled_quirks: bool,
    ) -> Result<ReductionResult, ReductionError> {
        Self::from_mesh(
            mesh,
            boundary,
            num_modes,
            gravity_shapes,
            false,
            compiled_quirks,
        )
    }

    /// `BuildWithRotations`: Euler beams with all six coordinates of the boundary nodes retained, at least one node.
    pub fn build_with_rotations(
        mesh: &SourceMesh,
        boundary: &[u32],
        num_modes: u32,
        gravity_shapes: bool,
        compiled_quirks: bool,
    ) -> Result<ReductionResult, ReductionError> {
        Self::from_mesh(
            mesh,
            boundary,
            num_modes,
            gravity_shapes,
            true,
            compiled_quirks,
        )
    }

    fn from_mesh(
        mesh: &SourceMesh,
        boundary: &[u32],
        num_modes: u32,
        gravity_shapes: bool,
        boundary_rotations: bool,
        compiled_quirks: bool,
    ) -> Result<ReductionResult, ReductionError> {
        let n = mesh.nodes.len();
        let least = if boundary_rotations { 1 } else { 3 };
        if boundary.len() < least || boundary.len() > n {
            return fail("FFRF boundary count is insufficient or exceeds the source node count; retain one xyzrot node or three noncollinear xyz nodes");
        }
        let nv: usize = mesh.nodes.iter().map(SourceNode::coordinates).sum();
        if nv > MAX_FULL_COORDINATES {
            return fail(format!(
                "FFRF model has {nv} FE coordinates, above the limit {MAX_FULL_COORDINATES} of this port"
            ));
        }
        if !mesh.is_small() {
            return fail(
                "FFRF model has too many elements, attached items or section points for this port",
            );
        }
        let mut result = ReductionResult::default();
        let mut offsets = vec![0];
        let mut m = Mat::zeros(nv, nv);
        let mut k = Mat::zeros(nv, nv);
        let mut position_error = Vec::with_capacity(n);
        for (i, node) in mesh.nodes.iter().enumerate() {
            if node.fixed {
                return fail(format!("FFRF source node {i} is fixed or unsupported"));
            }
            let (x0, x) = (node.reference, node.pose);
            let row = offsets[i];
            for a in 0..3 {
                m.add_at(row + a, row + a, node.mass);
            }
            if node.rotations {
                let turn = x0.rotation.conjugate() * x.rotation;
                let still = [x0, x]
                    .iter()
                    .all(|f| f.position.is_finite() && f.rotation.is_finite())
                    && turn.rotation_vector().is_some_and(|v| v.norm() <= 1e-12);
                if !still {
                    return fail(format!(
                        "FFRF source node {i} is not at a finite reference pose"
                    ));
                }
                let r = rotation_matrix(x.rotation);
                if let Some(j) = Mat::from_rows(3, 3, node.inertia.as_flattened()) {
                    let world = r.mul(&j).mul(&r.transpose());
                    for a in 0..3 {
                        for b in 0..3 {
                            m.add_at(row + 3 + a, row + 3 + b, world.get(a, b));
                        }
                    }
                }
            } else if !x0.position.is_finite() || !x.position.is_finite() {
                return fail(format!(
                    "FFRF source node {i} is not at a finite reference position"
                ));
            }
            position_error.push((x.position - x0.position).norm());
            result.reference_positions.push(x0.position);
            result.reference_rotations.push(if node.rotations {
                x0.rotation
            } else {
                Quat::IDENTITY
            });
            offsets.push(row + node.coordinates());
        }
        let length = reference_length(&result.reference_positions)?;
        for (i, &error) in position_error.iter().enumerate() {
            if super::exceeds(error, 1e-12 * length) {
                return fail(format!(
                    "FFRF source node {i} position differs from reference{}",
                    measured_limit(error, 1e-12 * length)
                ));
            }
        }
        result.node_dof_offsets = offsets.iter().map(|&o| o as u32).collect();
        let mut tetrahedra = Vec::new();
        let mut tetrahedron_elements = Vec::new();
        let mut surface = SurfaceBuilder::default();
        for (index, element) in mesh.elements.iter().enumerate() {
            let label = format!("FFRF element {index}");
            let e = assemble_element(&label, mesh, element, length, compiled_quirks, &mut result)?;
            let nodes = element.nodes();
            let stride = e.stiffness.rows() / nodes.len();
            for (i, &a) in nodes.iter().enumerate() {
                for (j, &b) in nodes.iter().enumerate() {
                    let (row, col) = (offsets[a as usize], offsets[b as usize]);
                    for x in 0..stride {
                        for y in 0..stride {
                            let at = (stride * i + x, stride * j + y);
                            k.add_at(row + x, col + y, e.stiffness.get(at.0, at.1));
                            m.add_at(row + x, col + y, e.mass.get(at.0, at.1));
                        }
                    }
                }
            }
            match element {
                SourceElement::Beam { .. } => {
                    if let Some(beam) = result.beam_recovery.last_mut() {
                        beam.element_index = index as u32;
                    }
                }
                SourceElement::Solid { nodes, material } => {
                    if let &[a, b, c, d] = nodes.as_slice() {
                        tetrahedra.push(Tetrahedron {
                            nodes: [a, b, c, d],
                            young_modulus: material.young,
                            poisson_ratio: material.poisson,
                        });
                        tetrahedron_elements.push(index as u32);
                    }
                    let corners = if nodes.len() < 8 || nodes.len() == 10 {
                        4
                    } else {
                        8
                    };
                    let mut center = Vec3::ZERO;
                    for &i in &nodes[..corners] {
                        center += result.reference_positions[i as usize] / corners as f64;
                    }
                    let added = if corners == 4 {
                        TETRA_FACE_NODES.iter().all(|f| {
                            let [a, b, c] = f.map(|i| nodes[i]);
                            surface.add_solid_face([a, b, c, 0], 3, center)
                        })
                    } else {
                        FACE_NODES
                            .iter()
                            .all(|f| surface.add_solid_face(f.map(|i| nodes[i]), 4, center))
                    };
                    if !added {
                        return fail(format!("{label} exceeds the surface limit of this port"));
                    }
                }
                SourceElement::Operators { .. } => {}
            }
        }
        let points: Vec<[f64; 3]> = result
            .reference_positions
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect();
        result.surface = surface.build(&points).unwrap_or_default();
        append_solid_recovery(&mut result, &tetrahedra, &tetrahedron_elements)?;
        let mut retained = vec![false; n];
        for (i, &id) in boundary.iter().enumerate() {
            let Some(node) = mesh
                .nodes
                .get(id as usize)
                .filter(|_| !retained[id as usize])
            else {
                return fail(format!(
                    "FFRF boundary node {i} is null, unlisted, or duplicated"
                ));
            };
            retained[id as usize] = true;
            result.boundary_indices.push(id);
            if boundary_rotations {
                if !node.rotations {
                    return fail(format!("FFRF boundary node {i} is not xyzrot"));
                }
                result
                    .model
                    .boundary_rotations
                    .push(node.reference.rotation);
            }
        }
        check_attached(mesh, &retained, boundary_rotations)?;
        Self::reduce(
            result,
            m,
            k,
            num_modes,
            gravity_shapes,
            boundary_rotations,
            length,
        )
    }
}

/// The checked matrices of one element in common axes. A beam also adds its [`BeamRecovery`].
fn assemble_element(
    label: &str,
    mesh: &SourceMesh,
    element: &SourceElement,
    length: f64,
    compiled_quirks: bool,
    result: &mut ReductionResult,
) -> Result<Operators, ReductionError> {
    let nodes = element.nodes();
    let beam = matches!(element, SourceElement::Beam { .. });
    let stride = if beam { 6 } else { 3 };
    let ne = stride * nodes.len();
    let supported = match element {
        SourceElement::Solid { nodes, .. } => matches!(nodes.len(), 4 | 8 | 10 | 20),
        SourceElement::Operators {
            stiffness,
            mass,
            force,
            ..
        } => {
            (3..=MAX_FULL_COORDINATES).contains(&ne)
                && stiffness.len() == ne * ne
                && mass.len() == ne * ne
                && force.len() == ne
        }
        SourceElement::Beam { .. } => true,
    };
    if !supported {
        return fail(format!("{label} has unsupported coordinates; supported: displacement-only elements and Euler beams"));
    }
    let mut p = Vec::with_capacity(nodes.len());
    for (i, &id) in nodes.iter().enumerate() {
        match mesh.nodes.get(id as usize) {
            Some(node) if node.rotations == beam => p.push(node.reference.position),
            _ => {
                return fail(format!(
                    "{label} local node {i} is unlisted or has incompatible coordinates"
                ))
            }
        }
    }
    let element_length = super::bounding_box_diagonal(&p);
    if !element_length.is_finite() || (beam && element_length == 0.) {
        return fail(format!("{label} has an invalid reference length"));
    }
    let mut inverse_scale = vec![1.; ne];
    if beam {
        for i in 0..nodes.len() {
            inverse_scale[stride * i + 3..stride * (i + 1)].fill(1. / element_length);
        }
    }
    let nonfinite = || ReductionError(format!("{label} has nonfinite operators"));
    let e = match element {
        SourceElement::Solid { material, .. } => solid(&p, *material, compiled_quirks),
        SourceElement::Operators {
            stiffness,
            mass,
            force,
            ..
        } => Mat::from_rows(ne, ne, stiffness)
            .zip(Mat::from_rows(ne, ne, mass))
            .map(|(stiffness, mass)| Operators {
                stiffness,
                mass,
                force: force.clone(),
            }),
        SourceElement::Beam {
            nodes,
            up,
            section,
            section_shape,
        } => {
            let frames = nodes.map(|id| mesh.nodes[id as usize].pose);
            let member = Member {
                nodes: [0, 1],
                up: *up,
                section: *section,
            };
            let o = Motion::assemble(&frames, &[member], &[])
                .and_then(|m| m.member_operators(0))
                .ok_or_else(nonfinite)?;
            // The element stiffness in the reference axes of the element.
            let local = Mat::from_rows(12, 12, o.stiffness.as_flattened()).ok_or_else(nonfinite)?;
            let axes = rotation_matrix(o.reference);
            let mut turn = Mat::zeros(12, 12);
            (0..4).for_each(|i| turn.set_block(3 * i, 3 * i, &axes));
            let mut stiffness = [[0.; 12]; 12];
            stiffness
                .as_flattened_mut()
                .copy_from_slice(turn.tr_mul(&local.mul(&turn)).data());
            result.beam_recovery.push(BeamRecovery {
                element_index: 0,
                node_a: nodes[0],
                node_b: nodes[1],
                reference_rotation: o.reference,
                stiffness,
                section_shape: section_shape.clone(),
            });
            let mut force = Vec::with_capacity(12);
            for load in o.internal {
                force.extend([load.force.x, load.force.y, load.force.z]);
                force.extend([load.torque.x, load.torque.y, load.torque.z]);
            }
            Mat::from_rows(12, 12, o.mass.as_flattened()).map(|mass| Operators {
                stiffness: local,
                mass,
                force,
            })
        }
    }
    .filter(|e| e.stiffness.is_finite() && e.mass.is_finite())
    .ok_or_else(nonfinite)?;
    let scaled = super::scale_operator(&e.stiffness, &inverse_scale);
    let force_error = e
        .force
        .iter()
        .zip(&inverse_scale)
        .fold(0., |norm, (f, s)| crate::math::hypot(norm, f * s));
    let force_limit = 1e-10 * scaled.norm() * element_length;
    if super::exceeds(force_error, force_limit) {
        return fail(format!(
            "{label} has nonzero elastic reference forces{}",
            measured_limit(force_error, force_limit)
        ));
    }
    if beam {
        for i in 0..nodes.len() {
            let block = |a: usize, b: usize| e.mass.block(6 * i + a, 6 * i + b, 3, 3).norm();
            let coupling = block(0, 3);
            let limit = 1e-12 * block(0, 0).sqrt() * block(3, 3).sqrt();
            if super::exceeds(coupling, limit) {
                return fail(format!(
                    "{label} local node {i} has translation-rotation mass coupling (offset mass center){}",
                    measured_limit(coupling, limit)
                ));
            }
        }
    }
    let mut rigid = Mat::zeros(ne, 6);
    for (i, &x) in p.iter().enumerate() {
        rigid.set_block(stride * i, 0, &Mat::identity(3));
        rigid.set_block(stride * i, 3, &skew(x - p[0]).scale(-1.));
        if beam {
            rigid.set_block(stride * i + 3, 3, &Mat::identity(3));
        }
    }
    let scale = if element_length > 0. {
        element_length
    } else {
        length
    };
    let scaled_rigid = scaled_rigid_basis(&rigid, &inverse_scale, scale);
    let rigid_error = scaled.mul(&scaled_rigid).norm();
    let rigid_limit = 1e-10 * scaled.norm() * scaled_rigid.norm();
    if super::exceeds(rigid_error, rigid_limit) {
        return fail(format!(
            "{label} stiffness does not annihilate all six rigid motions{}",
            measured_limit(rigid_error, rigid_limit)
        ));
    }
    Ok(e)
}

/// Loads, contacts and constraints may only touch the retained coordinates (ChFfrfReduction.cpp:534).
fn check_attached(
    mesh: &SourceMesh,
    retained: &[bool],
    boundary_rotations: bool,
) -> Result<(), ReductionError> {
    let reject = |i: usize, kind: &str| {
        fail(format!(
            "FFRF source node {i} has {kind}; make it a boundary node and apply the load in the reduced system"
        ))
    };
    let turns = |i: usize| mesh.nodes[i].rotations && !(retained[i] && boundary_rotations);
    for (i, node) in mesh.nodes.iter().enumerate() {
        if !retained[i] && loaded(node.force) {
            return reject(i, "an applied force");
        }
        if turns(i) && loaded(node.torque) {
            return reject(i, "an applied torque on internal rotations");
        }
    }
    for (kind, items) in [
        ("attached load", &mesh.loads),
        ("contact surface", &mesh.contacts),
    ] {
        for (index, nodes) in items.iter().enumerate() {
            for &id in nodes {
                let i = id as usize;
                if i >= retained.len() {
                    return fail(format!("FFRF {kind} {index} has the unlisted node {i}"));
                }
                if !retained[i] || turns(i) {
                    return reject(i, &format!("{kind} {index} on internal coordinates"));
                }
            }
        }
    }
    let stride = if boundary_rotations { 6 } else { 3 };
    for (row, entries) in mesh.constraints.iter().enumerate() {
        for &(id, coordinate) in entries {
            let (i, coordinate) = (id as usize, usize::from(coordinate));
            if mesh
                .nodes
                .get(i)
                .is_none_or(|n| coordinate >= n.coordinates())
            {
                return fail(format!("FFRF constraint {row} has an unlisted coordinate"));
            }
            if !retained[i] || coordinate >= stride {
                return fail(format!("FFRF constraint {row} references source node {i} internal coordinates; recreate it on boundary nodes in the reduced system"));
            }
        }
    }
    Ok(())
}
