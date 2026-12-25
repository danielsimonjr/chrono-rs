use super::*;

#[test]
fn rejected_calls_keep_the_vectors_and_the_field() {
    let mut f = NodeField::new(FieldKind::Displacement3D).unwrap();
    f.add_field_node(7, &FieldNode::new(Vec3::new(1., 2., 3.)))
        .unwrap();
    f.add_node(9).unwrap();
    f.setup();
    let before = f.clone();
    let mut x = vec![5.; 5];
    let mut v = vec![6.; 6];
    // Six coordinates do not fit in five values.
    assert_eq!(
        f.int_state_gather(0, &mut x, 0, &mut v),
        Err(Error::OutOfRange)
    );
    assert_eq!(x, vec![5.; 5]);
    assert_eq!(
        f.int_state_scatter(1, &v, 0, &v, 2.),
        Err(Error::OutOfRange)
    );
    assert_eq!(
        f.int_state_scatter(usize::MAX, &v, 0, &v, 2.),
        Err(Error::OutOfRange)
    );
    assert_eq!(f, before);
    let d = f.node_data_mut(7).unwrap();
    assert_eq!(
        d.set_pos(Vec3::new(f64::NAN, 0., 0.)),
        Err(Error::InvalidInput)
    );
    assert_eq!(d.set_state(&[1., 2.]), Err(Error::WrongKind));
    assert_eq!(d.set_node_mass(f64::INFINITY), Err(Error::InvalidInput));
    assert_eq!(f, before);
    assert!(f.node_data(8).is_none() && !f.remove_node(8));
    assert!(f
        .add_field_node(8, &FieldNode::new(Vec3::new(f64::NAN, 0., 0.)))
        .is_err());
    assert_eq!(f, before);
}

#[test]
fn kinds_and_limits() {
    assert!(FieldKind::Generic(0).validate().is_err());
    assert!(NodeField::new(FieldKind::Generic(MAX_GENERIC_STATES + 1)).is_none());
    assert!(FieldData::new(FieldKind::Generic(MAX_GENERIC_STATES)).is_some());
    let mut t = FieldData::new(FieldKind::Temperature).unwrap();
    assert!(t.is_first_order() && t.pos().is_none() && t.set_pos(Vec3::ZERO).is_err());
    assert_eq!(t.potential(), None);
    t.set_state_dt(&[300.]).unwrap();
    assert_eq!((t.temperature(), t.dummy()), (Some(300.), Some(0.)));
    assert_eq!(t.offset_pos_level(), None, "no offset before a setup");
    let mut f = NodeField::new(FieldKind::Scalar).unwrap();
    for n in 0..MAX_FIELD_NODES {
        f.add_node(n).unwrap();
    }
    assert_eq!(f.add_node(MAX_FIELD_NODES), Err(Error::InvalidInput));
    // A node already held keeps its data.
    f.node_data_mut(3).unwrap().set_state(&[4.]).unwrap();
    f.add_node(3).unwrap();
    assert_eq!(f.node_data(3).unwrap().state(), &[4.]);
    assert_eq!(f.num_nodes(), MAX_FIELD_NODES);
}

#[test]
fn free_offsets_skip_fixed_entries() {
    assert_eq!(
        free_offsets([false, true, false], 3),
        (vec![Some(0), None, Some(3)], 6)
    );
    let node = FieldNode::new(Vec3::new(1., 2., 3.));
    assert_eq!(node.clone().reference_pos(), Vec3::new(1., 2., 3.));
    assert_eq!(node.compiled_copy().reference_pos(), Vec3::ZERO);
}
