use super::*;
use crate::field::stress::{Elastic, StressMaterial};
use crate::math::Quat;

fn material() -> StressMaterial {
    StressMaterial::StVenant(Elastic::new(1e7, 0.3, 1000.).unwrap())
}

#[test]
fn box_counts_volume_and_sides() {
    let frame = Frame::new(
        Vec3::new(0.1, -0.2, 0.3),
        Quat::from_axis_angle(Vec3::new(1., 2., 2.).normalized(), 0.4),
    );
    for cells in [Cells::Hexahedra, Cells::Tetrahedra] {
        let b = VolumeBox::new(cells, frame, [3, 2, 4], [0.6, 0.4, 1.2]).unwrap();
        assert_eq!(b.nodes.len(), 4 * 3 * 5);
        let per = if cells == Cells::Hexahedra { 1 } else { 6 };
        assert_eq!(b.elements.len(), per * 24);
        let mut m = DeformationModel::new(material()).unwrap();
        assert_eq!(b.add_to(&mut m).unwrap(), (0, 0));
        // Every element has a positive Jacobian (add_* would refuse it) and
        // the boundary search finds exactly the six side lists.
        let mut sides: Vec<Face> = b.faces.iter().flatten().copied().collect();
        sides.sort();
        assert_eq!(
            sides.len(),
            per * 2 * (3 * 2 + 2 * 4 + 3 * 4) / if per == 1 { 1 } else { 3 }
        );
        assert_eq!(faces_from_boundary(&m, false), sides);
        // The nodes on the x high side select its faces.
        let far: Vec<usize> = (0..b.nodes.len()).filter(|n| n / 15 == 3).collect();
        let mut hi = b.faces[1].clone();
        hi.sort();
        assert_eq!(faces_from_node_set(&m, &far), hi);
    }
}

#[test]
fn compiled_boundary_keys_on_the_first_node() {
    // One hexahedron: faces 0, 2 and 4 start at node 0 and collide.
    let b = VolumeBox::new(Cells::Hexahedra, Frame::IDENTITY, [1, 1, 1], [1., 1., 1.]).unwrap();
    let mut m = ThermalModel::new(crate::field::heat::ThermalMaterial::default());
    b.add_to(&mut m).unwrap();
    assert_eq!(faces_from_boundary(&m, false).len(), 6);
    let compiled: Vec<usize> = faces_from_boundary(&m, true)
        .iter()
        .map(|f| f.face)
        .collect();
    assert_eq!(compiled, [1, 3, 5]);
}

#[test]
fn rejections_leave_the_model_unchanged() {
    for (layers, size) in [
        ([0, 1, 1], [1., 1., 1.]),
        ([1, 1, 1], [0., 1., 1.]),
        ([1, 1, 1], [1., f64::NAN, 1.]),
        ([15, 15, 15], [1., 1., 1.]),
        ([usize::MAX, 2, 2], [1., 1., 1.]),
        // 8000 nodes for 1999 elements: the node limit alone refuses it.
        ([1999, 1, 1], [1., 1., 1.]),
    ] {
        assert!(VolumeBox::new(Cells::Hexahedra, Frame::IDENTITY, layers, size).is_err());
    }
    // 7 × 7 × 7 cells give 2058 tetrahedra, above the element limit.
    assert!(VolumeBox::new(Cells::Tetrahedra, Frame::IDENTITY, [7, 7, 7], [1.; 3]).is_err());
    let b = VolumeBox::new(Cells::Tetrahedra, Frame::IDENTITY, [6, 6, 9], [1.; 3]).unwrap();
    assert_eq!(b.elements.len(), 1944);
    let mut m = DeformationModel::new(material()).unwrap();
    b.add_to(&mut m).unwrap();
    let before = (m.node_count(), m.element_count());
    let more = VolumeBox::new(Cells::Tetrahedra, Frame::IDENTITY, [3, 3, 3], [1.; 3]).unwrap();
    assert_eq!(more.add_to(&mut m), Err(Error::InvalidInput));
    let small = VolumeBox::new(Cells::Tetrahedra, Frame::IDENTITY, [2, 2, 2], [1.; 3]).unwrap();
    assert_eq!((m.node_count(), m.element_count()), before);
    // A second box goes after the first.
    let mut t = ThermoDeformationModel::new(&crate::field::heat::ThermoelasticMaterial::new(
        material(),
        crate::field::heat::ThermalMaterial::default(),
    ))
    .unwrap();
    assert_eq!(small.add_to(&mut t).unwrap(), (0, 0));
    assert_eq!(small.add_to(&mut t).unwrap(), (27, 48));
    assert_eq!(t.mechanics().element_nodes(48).unwrap()[0], 27);
}
