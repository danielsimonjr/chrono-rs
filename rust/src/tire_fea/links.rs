// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChFEATire::Initialize`: the pressure, contact surface and rim connections
//! of a deformable tire, and the force of the tire on its wheel.
use super::{Error, Region, Shell, TireMesh, TireNode, TireSpec, WheelFrame};
use crate::{
    hexa::FACE_NODES,
    math::{Quat, Vec3},
    vehicle_cosim::TerrainForce,
};
use std::collections::HashMap;

/// `ChTire::ContactSurfaceType`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ContactSurfaceType {
    /// Spheres at the nodes.
    #[default]
    NodeCloud,
    /// Triangles between the nodes.
    TriangleMesh,
}

/// Arguments of `ChTire::SetContactSurfaceType`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactSettings {
    pub surface: ContactSurfaceType,
    /// Sphere radius of the cloud or sweep radius of the triangles in m.
    pub size: f64,
    /// Collision family. The C++ class stores it and gives the contact
    /// surface no family (`ChANCFTire.cpp:48-63`); the caller applies it here.
    pub family: u8,
}

impl Default for ContactSettings {
    /// `NODE_CLOUD` with 0.01 m and family 13.
    fn default() -> Self {
        Self {
            surface: ContactSurfaceType::NodeCloud,
            size: 0.01,
            family: 13,
        }
    }
}

/// The switches of `ChDeformableTire` and `ChFEATire`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TireOptions {
    /// `EnablePressure` with the value of `SetPressure` in Pa. A value that is
    /// not positive selects the default pressure. None disables the pressure.
    pub pressure: Option<f64>,
    /// `EnableContact` with the surface; None disables the contact.
    pub contact: Option<ContactSettings>,
    /// `EnableRimConnection`.
    pub rim: bool,
}

impl Default for TireOptions {
    /// All three enabled, as the C++ constructors leave them.
    fn default() -> Self {
        Self {
            pressure: Some(0.),
            contact: Some(ContactSettings::default()),
            rim: true,
        }
    }
}

/// `ChContactSurfaceNodeCloud` or `ChContactSurfaceMesh` of a tire.
#[derive(Clone, Debug, PartialEq)]
pub enum ContactSurface {
    /// Every node of the mesh, a sphere of this radius in m.
    Nodes(f64),
    /// Triangles of node indices and their sweep radius in m.
    Faces(Vec<[usize; 3]>, f64),
}

/// The links between a rim node and the wheel that `CreateRimConnections`
/// adds, in the wheel frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RimConnection {
    pub node: usize,
    /// Attachment point in m (`ChLinkNodeFrame`, `ChLinkMateFix`).
    pub point: Vec3,
    /// ANCF: the frame of `ChLinkNodeSlopeFrame`, X along the slope. Reissner:
    /// the rotation of the node at the connection.
    pub rotation: Quat,
    /// A `ChLinkMateFix` that holds the whole node frame.
    pub fixed: bool,
}

impl RimConnection {
    /// The connection of the node `n` with the index `node` to the body `frame`, whole (`fixed`)
    /// or by its position and slope direction.
    pub(crate) fn new(
        node: usize,
        n: &TireNode,
        fixed: bool,
        frame: &WheelFrame,
    ) -> Result<Self, Error> {
        if !frame.is_valid() {
            return Err(Error::InvalidInput);
        }
        let rotation = if fixed {
            frame.rotation.conjugate() * n.rotation
        } else {
            along(frame.local(n.slope)).ok_or(Error::Element)?
        };
        Ok(Self {
            node,
            point: frame.local(n.position - frame.position),
            rotation,
            fixed,
        })
    }
}

/// A deformable tire as `Initialize` leaves it.
#[derive(Clone, Debug, PartialEq)]
pub struct TireAssembly {
    pub mesh: TireMesh,
    /// `GetPressure` in Pa, or None when disabled. Its loads are
    /// [super::analysis::pressure_forces].
    pub pressure: Option<f64>,
    pub contact: Option<ContactSurface>,
    /// Material snapshot of this surface, absent when contact is disabled.
    pub contact_material: Option<crate::physics::contact_material::ContactMaterialSmc>,
    pub rim: Vec<RimConnection>,
}

impl WheelFrame {
    fn local(&self, v: Vec3) -> Vec3 {
        let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| self.direction(e));
        Vec3::new(axes[0].dot(v), axes[1].dot(v), axes[2].dot(v))
    }
}

/// The rotation whose X axis is the direction `d` (`ChMatrix33::SetFromAxisX`).
fn along(d: Vec3) -> Option<Quat> {
    let [x, y, z] = d.normalized().direction_axes_as_x(None)?;
    Some(Quat::from_axes(x, y, z))
}

impl TireSpec {
    /// `ChFEATire::Initialize` on a wheel of the spindle `frame` whose centre
    /// is `offset` m along the spindle Y axis. The C++ class builds the mesh
    /// at the spindle centre whatever the offset (`ChFEATire.cpp:64`), so the
    /// two tires of a double wheel coincide; `compiled_quirks` keeps that.
    pub fn assemble(
        &self,
        frame: &WheelFrame,
        offset: f64,
        options: &TireOptions,
        compiled_quirks: bool,
    ) -> Result<TireAssembly, Error> {
        let pressure = match options.pressure {
            Some(p) if !p.is_finite() => return Err(Error::InvalidInput),
            Some(p) => Some(self.effective_pressure(p)),
            None => None,
        };
        if !offset.is_finite() {
            return Err(Error::InvalidInput);
        }
        let contact_material = if let Some(c) = options.contact {
            if !(c.size >= 0. && c.size.is_finite()) || c.family > 15 {
                return Err(Error::InvalidInput);
            }
            Some(self.contact_material().ok_or(Error::InvalidInput)?)
        } else {
            None
        };
        let shift = if compiled_quirks { 0. } else { offset };
        let arm = Vec3::new(0., shift, 0.);
        let mounted = WheelFrame {
            position: frame.point(arm),
            velocity: frame.point_speed(arm),
            ..*frame
        };
        let mesh = self.build(&mounted, compiled_quirks)?;
        let contact = options.contact.map(|c| match c.surface {
            ContactSurfaceType::NodeCloud => ContactSurface::Nodes(c.size),
            ContactSurfaceType::TriangleMesh => ContactSurface::Faces(mesh.surface_faces(), c.size),
        });
        let rim = if options.rim {
            mesh.rim_connections(frame)?
        } else {
            Vec::new()
        };
        Ok(TireAssembly {
            mesh,
            pressure,
            contact,
            contact_material,
            rim,
        })
    }
}

impl TireMesh {
    /// The triangles of `ChFEATire::GetSurfaceMesh`
    /// (`ChContactSurfaceMesh::AddFacesFromBoundary` with outward normals):
    /// two per face of a lug that no other lug element shares, then two per
    /// four-node and six per eight-node shell element.
    pub fn surface_faces(&self) -> Vec<[usize; 3]> {
        let lugs = || self.elements.iter().filter(|e| e.region == Region::Lug);
        let quads = |nodes: &[usize]| FACE_NODES.map(|face| face.map(|i| nodes[i]));
        let key = |mut q: [usize; 4]| {
            q.sort_unstable();
            q
        };
        let mut shared = HashMap::new();
        for quad in lugs().flat_map(|e| quads(&e.nodes)) {
            *shared.entry(key(quad)).or_insert(0) += 1;
        }
        let mut faces = Vec::new();
        for q in lugs().flat_map(|e| quads(&e.nodes)) {
            if shared[&key(q)] == 1 {
                faces.push([q[0], q[1], q[2]]);
                faces.push([q[0], q[2], q[3]]);
            }
        }
        for e in self.elements.iter().filter(|e| e.region != Region::Lug) {
            match *e.nodes.as_slice() {
                [a, b, c, d] => faces.extend([[a, b, d], [b, c, d]]),
                [a, b, c, d, e, f, g, h] => {
                    faces.extend([
                        [a, e, h],
                        [b, f, e],
                        [c, g, f],
                        [d, h, g],
                        [h, e, g],
                        [f, g, e],
                    ]);
                }
                _ => {}
            }
        }
        faces
    }

    /// `CreateRimConnections`: fix the rim nodes to the wheel `frame` where
    /// they are now. An ANCF node keeps its position and the direction of its
    /// slope, a Reissner node its whole frame.
    pub fn rim_connections(&self, frame: &WheelFrame) -> Result<Vec<RimConnection>, Error> {
        if !frame.is_valid() {
            return Err(Error::InvalidInput);
        }
        self.rim_nodes
            .iter()
            .map(|&node| {
                let n = self.nodes.get(node).ok_or(Error::InvalidInput)?;
                RimConnection::new(node, n, self.shell == Shell::Reissner, frame)
            })
            .collect()
    }

    /// `GetConstraintViolation` of a connection for the present node states
    /// and wheel frame: the position error in link axes in m, then the two
    /// slope components across the held direction and a zero, or the vector
    /// part of the relative rotation of a fixed node.
    pub fn rim_violation(&self, c: &RimConnection, frame: &WheelFrame) -> Option<[Vec3; 2]> {
        let n = self.nodes.get(c.node)?;
        let gap = frame.local(n.position - frame.point(c.point));
        Some(if c.fixed {
            let turn = c.rotation.conjugate() * (frame.rotation.conjugate() * n.rotation);
            [c.rotation.conjugate().rotate(gap), turn.vector()]
        } else {
            let slope = c.rotation.conjugate().rotate(frame.local(n.slope));
            [gap, Vec3::new(slope.y, slope.z, 0.)]
        })
    }
}

/// `ChFEATire::ReportTireForce`: the resultant of the rim connections on the
/// wheel at the wheel centre `offset` m along the spindle Y axis. A reaction
/// is the force in N and moment in N·m on the wheel at the attachment point;
/// the force of an ANCF link is in wheel axes, its moment and both of a fixed
/// link in the axes of the link rotation. The moments are about the spindle
/// centre while the reported point is the wheel centre, as in C++. Returns
/// None when the counts differ or a value is not finite.
pub fn rim_force(
    connections: &[RimConnection],
    reactions: &[[Vec3; 2]],
    frame: &WheelFrame,
    offset: f64,
) -> Option<TerrainForce> {
    if connections.len() != reactions.len() || !frame.is_valid() {
        return None;
    }
    let mut total = TerrainForce {
        point: frame.point(Vec3::new(0., offset, 0.)),
        ..TerrainForce::default()
    };
    for (c, &[force, moment]) in connections.iter().zip(reactions) {
        let turned = |v| frame.direction(c.rotation.rotate(v));
        let force = if c.fixed {
            turned(force)
        } else {
            frame.direction(force)
        };
        total.force += force;
        total.moment += frame.direction(c.point).cross(force) + turned(moment);
    }
    let finite = [total.point, total.force, total.moment]
        .iter()
        .all(|v| v.is_finite());
    finite.then_some(total)
}
