//! `ChCollisionModel` against compiled C++ (src/tests/rust/collision-model.sh):
//! shapes added by frame, by end points and from another model, the family
//! calls, envelope and margin, the copy, `SetAllShapesMaterial` and `Clear`.
use chrono_rs::{
    collision::{
        CollisionModel, CollisionShape, CollisionShapeInstance, CollisionShapeType, ModelDefaults,
    },
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMethod},
        Body,
    },
};

// Frame composition and the rotated bounds round like C++; the cylinder
// frame comes from the port's segment frame, which may differ in the last
// bits of the quaternion.
const TOL: f64 = 1e-15;

fn frame(p: [f64; 3], axis: Vec3, angle: f64) -> Frame {
    Frame::new(
        Vec3::new(p[0], p[1], p[2]),
        Quat::from_axis_angle(axis, angle),
    )
}

fn row(step: usize, m: &CollisionModel, replacement: &ContactMaterial) -> Vec<f64> {
    let flag = |b: bool| f64::from(u8::from(b));
    let mut out = vec![
        step as f64,
        m.num_shapes() as f64,
        f64::from(m.family()),
        f64::from(m.family_group()),
        f64::from(m.family_mask()),
        flag(m.collides_with(3).unwrap()),
        flag(m.collides_with(5).unwrap()),
        f64::from(m.envelope()),
        f64::from(m.safe_margin()),
    ];
    for local in [true, false] {
        let b = m.bounding_box(local);
        out.extend([b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]);
    }
    let mut last = [0.; 10];
    let mut same = 0;
    let instance: Option<&CollisionShapeInstance> = m
        .num_shapes()
        .checked_sub(1)
        .and_then(|i| m.shape_instance(i));
    if let Some(si) = instance {
        let (p, q) = (si.frame.position, si.frame.rotation);
        let r = si.shape.radius().unwrap_or(0.);
        let h = si.shape.height().unwrap_or(0.);
        last = [
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            f64::from(si.shape.kind().code()),
            r,
            h,
        ];
        same = m
            .shape_instances()
            .iter()
            .filter(|s| s.shape.material() == Some(replacement))
            .count();
    }
    out.extend(last);
    out.push(same as f64);
    out
}

#[test]
fn collision_model_matches_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("collision-model.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 11);
    let nsc = Some(ContactMaterial::default_material(ContactMethod::Nsc));
    // A distinct NSC material, as the second make_shared in C++.
    let mut replacement = ContactMaterial::default_material(ContactMethod::Nsc);
    if let ContactMaterial::Nsc(m) = &mut replacement {
        assert!(m.friction.set_friction(0.75));
    }
    let mut m = CollisionModel::default();
    assert_eq!(
        f64::from(m.envelope()),
        f64::from(Body::NSC_ENVELOPE as f32)
    );
    assert_eq!(
        f64::from(m.safe_margin()),
        f64::from(Body::SAFE_MARGIN as f32)
    );
    let mut actual = vec![row(0, &m, &replacement)];
    let sphere = CollisionShape::sphere(nsc, 0.3).unwrap();
    assert!(m.add_shape(sphere, frame([1., 2., 3.], Vec3::X, 0.3)));
    actual.push(row(1, &m, &replacement));
    let cuboid = CollisionShape::cuboid(nsc, Vec3::new(1., 2., 3.)).unwrap();
    assert!(m.add_shape(cuboid, frame([-1., 0., 0.5], Vec3::Z, 0.7)));
    actual.push(row(2, &m, &replacement));
    assert!(m.add_cylinder(nsc, 0.2, Vec3::ZERO, Vec3::new(1., 1., 1.)));
    actual.push(row(3, &m, &replacement));
    let mut other = CollisionModel::default();
    let capsule = CollisionShape::capsule(nsc, 0.25, 1.5).unwrap();
    assert!(other.add_shape(capsule, frame([0., 1., 0.], Vec3::X, 0.5)));
    assert!(m.add_shapes(&other, frame([2., 0., 0.], Vec3::Y, 0.4)));
    actual.push(row(4, &m, &replacement));
    assert!(m.set_family(3) && m.disallow_collisions_with(5));
    actual.push(row(5, &m, &replacement));
    assert!(m.allow_collisions_with(5) && m.set_family_group(16) && m.set_family_mask(0x00FF));
    actual.push(row(6, &m, &replacement));
    assert!(m.set_envelope(0.02) && m.set_safe_margin(0.004));
    actual.push(row(7, &m, &replacement));
    m.set_contactable(Some(7));
    let copy = m.copied();
    assert_eq!((copy.contactable(), m.contactable()), (None, Some(7)));
    actual.push(row(8, &copy, &replacement));
    assert!(m.set_all_shapes_material(replacement));
    actual.push(row(9, &m, &replacement));
    m.clear();
    actual.push(row(10, &m, &replacement));
    let mut worst = 0f64;
    for (got, want) in actual.iter().zip(&rows) {
        assert_eq!(got.len(), want.len());
        for (k, (a, e)) in got.iter().zip(want).enumerate() {
            let err = if a == e { 0. } else { (a - e).abs() };
            worst = worst.max(err);
            assert!(err <= TOL, "step {} column {k}: {a} != {e}", want[0]);
        }
    }
    eprintln!(
        "collision-model: {} steps, largest error {worst:e}",
        rows.len()
    );
}

#[test]
fn collision_model_rejects_without_change() {
    let mut m = CollisionModel::default();
    for bad in [-1, 15, 99] {
        assert!(!m.set_family(bad));
        assert!(!m.allow_collisions_with(bad) && !m.disallow_collisions_with(bad));
        assert_eq!(m.collides_with(bad), None);
    }
    assert!(!m.set_family_group(0) && !m.set_family_group(3) && !m.set_family_group(-4));
    assert!(!m.set_family_mask(-1));
    assert!(!m.set_envelope(-0.1) && !m.set_safe_margin(f32::NAN));
    assert!(!m.add_cylinder(None, -0.1, Vec3::ZERO, Vec3::X));
    let nan = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    assert!(!m.add_shape(CollisionShape::empty(CollisionShapeType::Sphere), nan));
    assert!(!m.add_shapes(&CollisionModel::default(), nan));
    // Finite frames whose product overflows add nothing.
    let far = Frame::new(Vec3::new(1e308, 0., 0.), Quat::IDENTITY);
    let mut source = CollisionModel::default();
    assert!(source.add_shape(
        CollisionShape::empty(CollisionShapeType::Sphere),
        Frame::IDENTITY
    ));
    assert!(source.add_shape(CollisionShape::empty(CollisionShapeType::Sphere), far));
    assert!(!m.add_shapes(&source, far));
    assert_eq!(
        (
            m.family(),
            m.family_group(),
            m.family_mask(),
            m.num_shapes()
        ),
        (0, 1, 0x7FFF, 0)
    );
    // Coincident end points: as in ChCollisionModel.cpp:171, a cylinder of
    // height 0 whose frame takes the X direction of GetNormalized.
    let mut z = CollisionModel::default();
    assert!(z.add_cylinder(None, 0.1, Vec3::X, Vec3::X));
    assert!(z.add_cylinder(None, 0.1, Vec3::ZERO, Vec3::new(2., 0., 0.)));
    let (a, b) = (z.shape_instance(0).unwrap(), z.shape_instance(1).unwrap());
    assert_eq!((a.shape.height(), a.frame.position), (Some(0.), Vec3::X));
    assert_eq!(a.frame.rotation, b.frame.rotation);
    // A material of the other contact method is refused.
    let nsc = Some(ContactMaterial::default_material(ContactMethod::Nsc));
    assert!(m.add_shape(CollisionShape::sphere(nsc, 0.1).unwrap(), Frame::IDENTITY));
    assert!(!m.set_all_shapes_material(ContactMaterial::default_material(ContactMethod::Smc)));
    assert_eq!(m.shape_instance(0).unwrap().shape.material(), nsc.as_ref());
    assert!(m.shape_instance(1).is_none());
}

#[test]
fn suggested_defaults_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("collision-model-defaults.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let row = |d: &ModelDefaults| {
        let m = d.model();
        let own = [m.envelope(), m.safe_margin()].map(f64::from);
        vec![d.envelope(), d.margin(), own[0], own[1]]
    };
    let mut d = ModelDefaults::default();
    assert_eq!(row(&d), rows[0]);
    assert!(d.set_envelope(0.02) && d.set_margin(0.004));
    assert_eq!(row(&d), rows[1]);
    assert_eq!(row(&ModelDefaults::for_system(ContactMethod::Smc)), rows[2]);
    assert_eq!(row(&ModelDefaults::for_system(ContactMethod::Nsc)), rows[3]);
    for bad in [-1e-9, f64::NAN, f64::INFINITY, 1e39] {
        assert!(!d.set_envelope(bad) && !d.set_margin(bad));
        assert_eq!(row(&d), rows[1]);
    }
}
