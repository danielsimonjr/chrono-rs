//! Explicit motion of a unit tetrahedron after a 90° turn about Z.
use chrono_rs::{
    fea::{ExplicitMethod, Mesh, Projection},
    math::Vec3,
};

const METHODS: [ExplicitMethod; 4] = [
    ExplicitMethod::SemiImplicit,
    ExplicitMethod::Euler,
    ExplicitMethod::Heun,
    ExplicitMethod::RungeKutta,
];
const DT: f64 = 1. / 16.;
const ORIGIN: Vec3 = Vec3::new(3., -2., 1.);

fn rotated(fix_base: bool) -> Mesh {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, fix_base && p != Vec3::X).unwrap();
    }
    // Volume 1/6, nodal mass 1 kg, Young's modulus 96 Pa, Poisson ratio 0.
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    let local = [Vec3::ZERO, Vec3::Y, -Vec3::X, Vec3::Z];
    mesh.set_positions(&[0, 1, 2, 3].map(|i| (i, ORIGIN + local[i])))
        .unwrap();
    mesh
}

#[test]
fn rigid_rotation_and_translation_produce_no_elastic_acceleration() {
    let mut initial = rotated(false);
    initial.set_corotated(true);
    let velocity = Vec3::new(0.125, -0.5, 0.25);
    for i in 0..4 {
        initial.set_velocity(i, velocity).unwrap();
    }
    for method in METHODS {
        let mut mesh = initial.clone();
        for step in 1..=8 {
            mesh.step_with(DT, method).unwrap();
            let time = f64::from(step) * DT;
            assert_eq!(mesh.time(), time);
            for i in 0..4 {
                let node = mesh.node(i).unwrap();
                let expected = initial.node(i).unwrap().position + velocity * time;
                assert!((node.position - expected).norm() < 1e-13);
                assert!((node.velocity - velocity).norm() < 1e-13);
            }
        }
    }
}

#[test]
fn switching_back_to_linear_restores_the_original_small_strain_response() {
    let mut mesh = rotated(false);
    assert!(!mesh.corotated());
    let mut linear = mesh.clone();
    mesh.set_corotated(true);
    assert!(mesh.corotated());
    mesh.step(DT).unwrap();
    mesh.set_corotated(false);
    assert!(!mesh.corotated());
    mesh.step(DT).unwrap();
    linear.step(DT).unwrap();

    // The linear model sees strains xx = yy = -1 under this rotation.
    // Stresses of -96 Pa produce 16 N along X and Y on nodes 1 and 2.
    let velocities = [-Vec3::X - Vec3::Y, Vec3::X, Vec3::Y, Vec3::ZERO];
    for (i, velocity) in velocities.into_iter().enumerate() {
        let node = mesh.node(i).unwrap();
        assert_eq!(node.velocity, velocity);
        assert_eq!(node.position, linear.node(i).unwrap().position);
    }
}

#[test]
fn each_explicit_stage_uses_the_rotated_axial_restoring_force() {
    // The free corner moves along world Y. Its scalar extension u
    // satisfies u'' = -16 u, since E V / m = 16 and Poisson ratio is zero.
    let mut initial = rotated(true);
    initial.set_corotated(true);
    initial.set_position(1, ORIGIN + Vec3::Y * 1.125).unwrap();
    initial.set_velocity(1, Vec3::Y * -0.25).unwrap();
    let z = 16. * DT * DT;
    for method in METHODS {
        let mut mesh = initial.clone();
        let (mut u, mut v) = (0.125, -0.25);
        // Coefficients of the method's update matrix for the oscillator.
        let (a, b, d) = match method {
            ExplicitMethod::Euler => (1., DT, 1.),
            ExplicitMethod::SemiImplicit => (1. - z, DT, 1.),
            ExplicitMethod::Heun => (1. - z / 2., DT, 1. - z / 2.),
            ExplicitMethod::RungeKutta => {
                let diagonal = 1. - z / 2. + z * z / 24.;
                (diagonal, DT * (1. - z / 6.), diagonal)
            }
        };
        for _ in 0..8 {
            (u, v) = (a * u + b * v, -16. * b * u + d * v);
            mesh.step_with(DT, method).unwrap();
            let tip = mesh.node(1).unwrap();
            assert!((tip.position - ORIGIN - Vec3::Y * (1. + u)).norm() < 1e-12);
            assert!((tip.velocity - Vec3::Y * v).norm() < 1e-12);
        }
    }
}

#[test]
fn a_projected_link_shares_the_rotated_force_with_an_attached_mass() {
    let mut mesh = rotated(true);
    mesh.set_corotated(true);
    let point = ORIGIN + Vec3::Y * 1.125;
    mesh.set_position(1, point).unwrap();
    let other = mesh.add_node_with_mass(point, false, 3.).unwrap();
    let forces = mesh
        .step_projected(
            DT,
            ExplicitMethod::SemiImplicit,
            &[[1, other]],
            Projection::default(),
        )
        .unwrap();
    // The tip pulls with 2 N. The attached mass takes 3/4 of the load.
    assert!((forces[0] - Vec3::Y * 1.5).norm() < 1e-12);
    for i in [1, other] {
        let node = mesh.node(i).unwrap();
        assert!((node.velocity + Vec3::Y * (0.5 * DT)).norm() < 1e-13);
        assert!((node.position - point - node.velocity * DT).norm() < 1e-13);
    }
}

#[test]
fn invalid_trial_or_final_geometry_preserves_the_accepted_step() {
    let mut initial = rotated(true);
    initial.set_corotated(true);
    initial.step(DT).unwrap();
    initial.set_load(1, Vec3::X).unwrap();
    // A full step at 32 m/s crosses the opposite face. ChElementTetraCorot_4
    // negates the reflection of the mirrored element, so the Euler methods,
    // which only see the end of the step, accept it. RK4 reaches exactly
    // zero volume at half time and rejects the step.
    for method in METHODS {
        let mut mesh = initial.clone();
        mesh.set_velocity(1, -Vec3::Y * 32.).unwrap();
        let flat = method == ExplicitMethod::RungeKutta;
        assert_eq!(mesh.step_with(DT, method).is_err(), flat, "{method:?}");
    }
    // An overflowing trial geometry is rejected by every method.
    initial.set_velocity(1, -Vec3::Y * 1e300).unwrap();
    for method in METHODS {
        let mut mesh = initial.clone();
        assert!(mesh.step_with(DT, method).is_err(), "{method:?}");
        assert_eq!(mesh.time(), initial.time());
        assert!(mesh.corotated());
        for i in 0..4 {
            let (node, old) = (mesh.node(i).unwrap(), initial.node(i).unwrap());
            assert_eq!(
                (node.position, node.velocity, node.load),
                (old.position, old.velocity, old.load)
            );
        }
        let mut control = initial.clone();
        for m in [&mut mesh, &mut control] {
            m.set_velocity(1, -Vec3::Y * 32.).unwrap();
            m.step_with(DT / 8., method).unwrap();
        }
        let (retry, clean) = (mesh.node(1).unwrap(), control.node(1).unwrap());
        assert_eq!(
            (retry.position, retry.velocity),
            (clean.position, clean.velocity)
        );
    }
}
