//! A deformable tire on its spindle as a mesh with links, ready for a time step.
use super::{
    analysis::{layer_materials, shell, ShellElement},
    links::{RimConnection, TireAssembly},
    Error, NodeKind, Region, WheelFrame,
};
use crate::{
    ancf_core::Mesh,
    fea::step::{CorotHexa, Element, ReissnerShell},
    hexa,
    math::{Quat, Vec3},
};

/// The stepped mesh of a [`TireAssembly`]. Its nodes are those of the tire, in order, then the spindle.
#[derive(Clone, Debug)]
pub struct SteppedTire {
    pub mesh: Mesh<Element>,
    /// Node index of the spindle, a rotation node with the mass and inertia of the body.
    pub spindle: usize,
    /// The links of each rim connection: `ChLinkMateFix`, or `ChLinkNodeFrame` and `ChLinkNodeSlopeFrame`.
    pub rim_links: Vec<[usize; 2]>,
}

fn list(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

impl TireAssembly {
    /// Install just the nodes, keeping the local rotation of each Reissner
    /// node for the Bullet contact manifold even without a structural solve.
    pub(crate) fn shell_nodes(&self, of_mesh: Vec3) -> Result<Mesh<Element>, Error> {
        let refused = |_| Error::Element;
        let tire = &self.mesh;
        let mut mesh = Mesh::new_mixed(list(of_mesh)).map_err(refused)?;
        // ChANCFTire::CreateMeshANCF8 also creates the centre of each element, which no element uses. The sparse QR
        // of Chrono leaves the zero rows of such a node alone; here the node is fixed.
        let mut used = vec![false; tire.nodes.len()];
        for &n in tire.elements.iter().flat_map(|e| &e.nodes) {
            *used.get_mut(n).ok_or(Error::InvalidInput)? = true;
        }
        for (n, &used) in tire.nodes.iter().zip(&used) {
            let parts = [n.position, n.slope, n.curvature].map(list).concat();
            let rates = [n.velocity, n.slope_velocity, n.curvature_velocity]
                .map(list)
                .concat();
            let q = n.rotation;
            match n.kind {
                NodeKind::Frame => mesh.add_rotation_node(
                    list(n.position),
                    [q.w, q.x, q.y, q.z],
                    list(n.velocity),
                    list(n.angular_velocity),
                    !used,
                ),
                kind => {
                    let size = kind.coordinates();
                    mesh.add_node(&parts[..size], &rates[..size], !used)
                }
            }
            .map_err(refused)?;
        }
        Ok(mesh)
    }

    /// Build the tire before attaching it to a free or installed spindle.
    pub(crate) fn shell_mesh(
        &self,
        of_mesh: Vec3,
        compiled_quirks: bool,
    ) -> Result<Mesh<Element>, Error> {
        let refused = |_| Error::Element;
        let tire = &self.mesh;
        let mut mesh = self.shell_nodes(of_mesh)?;
        let materials = layer_materials(tire, compiled_quirks);
        for e in &tire.elements {
            let element = if e.region == Region::Lug {
                let [young, poisson, density, beta] =
                    tire.lug_material.ok_or(Error::InvalidMaterial)?;
                let material = hexa::Material::new(young, poisson, density)
                    .and_then(|m| m.with_damping(crate::tetra::Rayleigh { alpha: 0., beta }))
                    .map_err(|_| Error::InvalidMaterial)?;
                let corners: Vec<Vec3> = e
                    .nodes
                    .iter()
                    .filter_map(|&n| Some(tire.nodes.get(n)?.position))
                    .collect();
                let lug = hexa::Element::new(hexa::Kind::Hexa8, &corners, material, None)
                    .map_err(|_| Error::Element)?;
                Element::Hexa(Box::new(CorotHexa::new(lug)))
            } else {
                match shell(tire, e, &materials)? {
                    ShellElement::Ancf4(e) => Element::ShellAncf(e),
                    ShellElement::Ancf8(e) => Element::Solid(e),
                    ShellElement::Reissner(e) => Element::Reissner(Box::new(
                        ReissnerShell::new(*e).with_compiled_quirks(compiled_quirks),
                    )),
                }
            };
            let id = mesh.add_element(&e.nodes, element).map_err(refused)?;
            if let Some(p) = self.pressure.filter(|_| e.region != Region::Lug) {
                // ChLoaderPressure with SetPressure(-p) and two points per direction.
                mesh.add_pressure(id, -p, 2, false).map_err(refused)?;
            }
        }
        Ok(mesh)
    }

    /// The nodes (fixed where no element uses them), shells, lugs, pressure loads, lug attachments and rim links of
    /// the tire on the free body `frame` of `mass` kg with the inertia `inertia` (kg m², body axes). `gravity` (m/s²)
    /// acts on the tire when `automatic_gravity` is set (`ChMesh::SetAutomaticGravity`) and on the spindle in any
    /// case. `compiled_quirks` shares the damping matrices of the Reissner layers as compiled (see
    /// [`super::analysis::internal_forces`]).
    pub fn stepped(
        &self,
        frame: &WheelFrame,
        (mass, inertia): (f64, [[f64; 3]; 3]),
        gravity: Vec3,
        automatic_gravity: bool,
        compiled_quirks: bool,
    ) -> Result<SteppedTire, Error> {
        let refused = |_| Error::Element;
        let tire = &self.mesh;
        let of_mesh = if automatic_gravity {
            gravity
        } else {
            Vec3::ZERO
        };
        let mut mesh = self.shell_mesh(of_mesh, compiled_quirks)?;
        let q = frame.rotation;
        let turning = q.conjugate().rotate(frame.angular_velocity);
        let spindle = mesh
            .add_rotation_node(
                list(frame.position),
                [q.w, q.x, q.y, q.z],
                list(frame.velocity),
                list(turning),
                false,
            )
            .map_err(refused)?;
        let mut stepped = SteppedTire {
            mesh,
            spindle,
            rim_links: Vec::with_capacity(self.rim.len()),
        };
        let own_weight = if automatic_gravity {
            Vec3::ZERO
        } else {
            gravity
        };
        stepped.set_spindle_mass(mass, inertia, own_weight)?;
        let mesh = &mut stepped.mesh;
        for c in &self.rim {
            let links = if c.fixed {
                let link = mesh.mate_fix_link(c.node, spindle).map_err(refused)?;
                [mesh.add_link(link).map_err(refused)?; 2]
            } else {
                let point = mesh
                    .node_frame_link(c.node, spindle, None)
                    .map_err(refused)?;
                let slope = mesh
                    .node_slope_frame_link(c.node, spindle, None)
                    .map_err(refused)?;
                [
                    mesh.add_link(point).map_err(refused)?,
                    mesh.add_link(slope).map_err(refused)?,
                ]
            };
            stepped.rim_links.push(links);
        }
        for &(node, face) in &tire.lug_links {
            let link = mesh.node_face_link(node, face).map_err(refused)?;
            mesh.add_link(link).map_err(refused)?;
        }
        Ok(stepped)
    }
}

impl SteppedTire {
    /// Mass (kg) and inertia of the spindle, and its weight in the field `gravity` (m/s²) that the mesh does not
    /// apply itself.
    pub fn set_spindle_mass(
        &mut self,
        mass: f64,
        inertia: [[f64; 3]; 3],
        gravity: Vec3,
    ) -> Result<(), Error> {
        let weight = gravity * mass;
        if !weight.is_finite() {
            return Err(Error::InvalidInput);
        }
        self.mesh
            .set_node_mass(self.spindle, mass, inertia)
            .and_then(|_| self.mesh.set_force(self.spindle, list(weight)))
            .map_err(|_| Error::InvalidInput)
    }
}

/// The reaction of a rim connection on the wheel in the axes of [`super::links::rim_force`], from the links `links`
/// of the mesh as the last step and the present state leave them.
pub fn rim_reaction(
    mesh: &Mesh<Element>,
    spindle: usize,
    c: &RimConnection,
    links: [usize; 2],
) -> Option<[Vec3; 2]> {
    let vector = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    if !c.fixed {
        let on_node = links.map(|link| mesh.reaction_on_node(link));
        return Some([-vector(on_node[0]?), -vector(on_node[1]?)]);
    }
    // ChLinkMateGeneric::IntStateScatterReactions.
    let &[fx, fy, fz, mx, my, mz] = mesh.reactions(links[0])? else {
        return None;
    };
    let (force, moment) = (-Vec3::new(fx, fy, fz), -Vec3::new(mx, my, mz));
    let pose = |id: usize| {
        let (x, _) = mesh.node(id)?;
        let &[px, py, pz, w, x, y, z] = x else {
            return None;
        };
        Some((Vec3::new(px, py, pz), Quat::new(w, x, y, z)))
    };
    let ((node, turn), (body, frame)) = (pose(c.node)?, pose(spindle)?);
    let axes = frame * c.rotation;
    let arm = axes
        .conjugate()
        .rotate(node - (body + frame.rotate(c.point)));
    let relative = axes.conjugate() * turn;
    let torque = (moment * relative.w + relative.vector().cross(moment)) * 0.5;
    Some([force, arm.cross(force) + torque])
}
