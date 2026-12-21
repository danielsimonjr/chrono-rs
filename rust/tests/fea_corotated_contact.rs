//! A rotated, stretched tetrahedron collides with a free frictionless plate.
use chrono_rs::{
    fea::{
        Error, Mesh, Projection, RigidMesh, RigidTriangleHistory, StackContacts, SurfaceMaterial,
    },
    math::{Quat, Vec3},
};

const DT: f64 = 1. / 128.;

fn setup() -> (Mesh, RigidMesh) {
    let mut mesh = Mesh::default();
    for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(point, false).unwrap();
    }
    // Each vertex carries 1 kg. Rotate 90 degrees about Z, stretching
    // the original X edge by 1/8 m in the new world Y direction.
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    let base = Vec3::Z * 0.125;
    mesh.set_positions(&[
        (0, base),
        (1, base + Vec3::Y * 1.125),
        (2, base - Vec3::X),
        (3, base + Vec3::Z),
    ])
    .unwrap();
    mesh.set_corotated(true);
    let plate = RigidMesh {
        vertices: vec![
            Vec3::new(-4., -4., 0.),
            Vec3::new(8., -4., 0.),
            Vec3::new(-4., 8., 0.),
        ],
        faces: vec![[0, 1, 2]],
        mass: 12.,
        inertia: Vec3::new(64., 64., 64.),
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        velocity: Vec3::Z,
        angular_velocity: Vec3::ZERO,
    };
    (mesh, plate)
}

fn step(
    mesh: &mut Mesh,
    plate: &mut RigidMesh,
    history: &mut RigidTriangleHistory,
) -> Result<StackContacts, Error> {
    mesh.step_rigid_stack(
        DT,
        std::slice::from_mut(plate),
        &[[0, 2, 1]],
        [3. / 32., 1. / 32.],
        [1. / 64., 1. / 128.],
        &[SurfaceMaterial {
            friction: 0.,
            restitution: 0.,
        }; 2],
        0.,
        Projection::default(),
        history,
    )
}

#[test]
fn plate_impulse_and_rotated_elastic_forces_act_in_the_same_step() {
    let (mut mesh, mut plate) = setup();
    let contacts = step(&mut mesh, &mut plate, &mut RigidTriangleHistory::default()).unwrap();
    let impulse = contacts
        .surface
        .rigid
        .iter()
        .fold(Vec3::ZERO, |p, (_, hit)| p + hit.force * DT);
    assert!(impulse.z > 0.);
    assert!((plate.velocity * plate.mass + impulse - Vec3::Z * 12.).norm() < 1e-11);
    // The normal impulse leaves the in-plane response unchanged.
    // 12 Pa uniaxial stress times the reference volume gives 2 N.
    let mut momentum = Vec3::ZERO;
    for (i, fy) in [2., -2., 0., 0.].into_iter().enumerate() {
        let node = mesh.node(i).unwrap();
        assert!(node.velocity.x.abs() < 1e-12);
        assert!((node.velocity.y - fy * DT).abs() < 1e-12);
        momentum += node.velocity * node.mass;
    }
    assert!((momentum - impulse).norm() < 1e-11);
    assert_eq!(mesh.time(), DT);
}

fn motion(mesh: &Mesh) -> [(Vec3, Vec3); 4] {
    std::array::from_fn(|i| {
        let node = mesh.node(i).unwrap();
        (node.position, node.velocity)
    })
}

#[test]
fn contact_driven_inversion_rolls_back_mesh_and_plate_and_allows_retry() {
    let (mut mesh, mut plate) = setup();
    // The free predictor is valid. Only the projected impact drives the
    // base past the unloaded apex during this step.
    mesh.clone().step(DT).unwrap();
    plate.velocity = Vec3::Z * 512.;
    // The linear mode has no orientation guard. Confirm that this same
    // collision actually drives the tetrahedron through inversion.
    let mut linear = mesh.clone();
    linear.set_corotated(false);
    step(
        &mut linear,
        &mut plate.clone(),
        &mut RigidTriangleHistory::default(),
    )
    .unwrap();
    assert!(linear.tetra_corotated(0).is_err());

    let before = motion(&mesh);
    let initial_plate = plate.clone();
    let mut history = RigidTriangleHistory::default();
    assert!(step(&mut mesh, &mut plate, &mut history).is_err());
    assert_eq!(mesh.time(), 0.);
    assert_eq!(motion(&mesh), before);
    assert_eq!(plate, initial_plate);

    plate.velocity = Vec3::Z;
    let retry = step(&mut mesh, &mut plate, &mut history).unwrap();
    let (mut fresh, mut other) = setup();
    let expected = step(&mut fresh, &mut other, &mut RigidTriangleHistory::default()).unwrap();
    assert_eq!(retry, expected);
    assert_eq!(motion(&mesh), motion(&fresh));
    assert_eq!(plate, other);
}
