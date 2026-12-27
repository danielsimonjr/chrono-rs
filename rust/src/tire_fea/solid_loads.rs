// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Loads, contact geometry and rim links of a ChSolidFEATire.
use crate::{
    ancf_core::Error,
    fea::{
        contact::{
            boundary::{BoundaryOptions, SkinElement},
            mesh_surface::MeshFace,
            surface::{ContactSurface, SurfaceKind},
            ContactNode, NodeKind,
        },
        step::{Element, Mesh},
    },
    math::Vec3,
    physics::contact_material::ContactMaterial,
};

/// Attach positive internal pressure in Pa, opposite the face normal. As in
/// ChSolidFEATire, select by all three corners, independently of the outer skin.
/// Consumes the bare mesh so a partial installation cannot escape on failure.
pub fn pressure_loads(
    mut mesh: Mesh,
    internal: &[usize],
    pressure: f64,
    compiled_quirks: bool,
) -> Result<Mesh, Error> {
    if !pressure.is_finite() || pressure < 0.0 {
        return Err(Error::InvalidInput);
    }
    let surface = mesh.add_mesh_surface(&[], Some(internal))?;
    for face in mesh
        .mesh_surface(surface)
        .ok_or(Error::InvalidInput)?
        .to_vec()
    {
        let MeshFace::Tetrahedron { element, face } = face else {
            return Err(Error::InvalidInput);
        };
        // ChLoaderPressure defaults to one integration point and SetStiff(false).
        mesh.add_face_pressure(element, face, pressure, 1, false, compiled_quirks)?;
    }
    Ok(mesh)
}

/// Snapshot of the solid tire before adding the spindle. A node cloud uses the
/// specified radius (m). The triangle mesh uses AddFacesFromBoundary defaults.
pub fn contact_surface(
    mesh: &Mesh,
    kind: SurfaceKind,
    radius: f64,
    material: ContactMaterial,
    compiled_quirks: bool,
) -> Result<ContactSurface, Error> {
    let mut surface = ContactSurface::new(kind, Some(material), None);
    surface.set_compiled_quirks(compiled_quirks);
    for i in 0..mesh.node_count() {
        let Some(([x, y, z], [vx, vy, vz])) = mesh.node(i) else {
            return Err(Error::InvalidInput);
        };
        let mut node = ContactNode::new(NodeKind::Xyz, Vec3::new(*x, *y, *z));
        node.pos_dt = Vec3::new(*vx, *vy, *vz);
        node.fixed = mesh.node_fixed(i).ok_or(Error::InvalidInput)?;
        node.offset_x = 3 * i;
        node.offset_w = 3 * i;
        surface.add_node(node).map_err(|_| Error::InvalidInput)?;
    }
    match kind {
        SurfaceKind::NodeCloud => surface.add_all_nodes(radius),
        SurfaceKind::Mesh => {
            let mut elements = Vec::with_capacity(mesh.element_count());
            for i in 0..mesh.element_count() {
                let Some((nodes, Element::Tetra(_))) = mesh.element(i) else {
                    return Err(Error::InvalidInput);
                };
                elements.push(SkinElement::Tetrahedron(
                    nodes.try_into().map_err(|_| Error::InvalidInput)?,
                ));
            }
            surface.add_faces_from_boundary(&elements, BoundaryOptions::default())
        }
        SurfaceKind::SegmentSet => return Err(Error::InvalidInput),
    }
    .map_err(|_| Error::InvalidInput)?;
    Ok(surface)
}

/// Install one ChLinkNodeFrame per connected position node, in node set order.
/// The spindle is a rotation node added by the calling vehicle.
pub fn rim_connections(mut mesh: Mesh, spindle: usize, connected: &[usize]) -> Result<Mesh, Error> {
    for &id in connected {
        if mesh.node(id).is_none_or(|(x, _)| x.len() != 3) {
            return Err(Error::InvalidInput);
        }
        let link = mesh.node_frame_link(id, spindle, None)?;
        mesh.add_link(link)?;
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        ancf_core::Link, fea::step::CorotTetra, physics::contact_material::ContactMethod,
        tetra::Rayleigh,
    };

    fn bare() -> Mesh {
        let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
        let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        for p in points {
            mesh.add_node(&p, &[0.; 3], false).unwrap();
        }
        let tetra = CorotTetra::new(
            points.map(|[x, y, z]| Vec3::new(x, y, z)),
            1000.,
            1e6,
            0.3,
            Rayleigh::default(),
        )
        .unwrap();
        mesh.add_element(&[0, 1, 2, 3], Element::Tetra(Box::new(tetra)))
            .unwrap();
        mesh
    }

    #[test]
    fn pressure_on_inner_face() {
        let mesh = pressure_loads(bare(), &[0, 1, 2], 60., false).unwrap();
        assert_eq!(mesh.mesh_surface(0).unwrap().len(), 1);
        // Area 1/2 times 60 Pa, distributed equally into the material.
        let forces = mesh.residual_forces().unwrap();
        assert_eq!(forces.len(), 12);
        for (i, &force) in forces.iter().enumerate() {
            let expected = if matches!(i, 2 | 5 | 8) { 10. } else { 0. };
            assert!((force - expected).abs() < 1e-9, "{forces:?}");
        }
        assert!(pressure_loads(bare(), &[4], 60., false).is_err());
    }

    #[test]
    fn cloud_skin_and_rim() {
        let mut mesh = bare();
        let material = ContactMaterial::default_material(ContactMethod::Smc);
        let cloud =
            contact_surface(&mesh, SurfaceKind::NodeCloud, 0.01, material.clone(), false).unwrap();
        assert_eq!(cloud.cloud_nodes(), vec![0, 1, 2, 3]);
        let skin = contact_surface(&mesh, SurfaceKind::Mesh, 0., material, false).unwrap();
        assert_eq!(skin.triangles_xyz().len(), 4);
        let spindle = mesh
            .add_rotation_node([1., 0., 0.], [1., 0., 0., 0.], [0.; 3], [0.; 3], true)
            .unwrap();
        let mesh = rim_connections(mesh, spindle, &[2, 1]).unwrap();
        assert!(matches!(
            mesh.link(0),
            Some(Link::NodeFrame {
                node: 2,
                body: 4,
                position: [-1., 1., 0.],
                ..
            })
        ));
        assert!(matches!(
            mesh.link(1),
            Some(Link::NodeFrame { node: 1, .. })
        ));
        assert!(mesh.link(2).is_none());
    }
}
