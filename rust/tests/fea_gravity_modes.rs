//! Gravity changes the applied weight without changing element or point inertia.
use chrono_rs::{
    fea::{ExplicitMethod, Mesh},
    math::{Frame, Vec3},
    truss::{DynamicBody, FrameLink, StaticBody},
};

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-12,
        "{actual:?} vs {expected:?}"
    );
}

fn patch(bar_density: f64) -> Mesh {
    let mut mesh = Mesh::new(-Vec3::X);
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, p != Vec3::X).unwrap();
    }
    mesh.set_point_mass(1, 5.).unwrap();
    mesh.add_bar(0, 1, 1., bar_density, 16., 0.).unwrap();
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    mesh.set_load(1, Vec3::X * 4.).unwrap();
    mesh
}

fn cases() -> [(Mesh, f64); 4] {
    // The tip has 5 kg of point mass, 2 kg of bar and 1 kg of tetrahedron.
    // With a persistent 4 N pull, the entries give the net axial force in N.
    // The default is ChMesh automatic gravity: the bar mass gets no weight.
    let initial = patch(4.);
    let mut lumped = initial.clone();
    lumped.use_lumped_gravity();
    let mut disabled = lumped.clone();
    disabled.set_automatic_gravity(false);
    let mut restored = disabled.clone();
    restored.set_automatic_gravity(true);
    [
        (initial, -2.),
        (lumped, -4.),
        (disabled, 4.),
        (restored, -2.),
    ]
}

#[test]
fn gravity_selection_applies_to_linear_and_corotated_static_equilibrium() {
    for (initial, force) in cases() {
        // Both the axial bar and the solid contribute 16 N/m.
        for nonlinear in [false, true] {
            let mut mesh = initial.clone();
            if nonlinear {
                mesh.solve_static_nonlinear(10, 1e-11).unwrap();
            } else {
                mesh.solve_static().unwrap();
            }
            let tip = mesh.node(1).unwrap();
            near(tip.position, Vec3::X * (1. + force / 32.));
            assert!((mesh.bar_state(0).unwrap().force - force / 2.).abs() < 1e-12);
            assert_eq!(tip.mass, 8.);
            assert_eq!(tip.load, Vec3::X * 4.);
            assert_eq!(mesh.gravity, -Vec3::X);
        }
    }
}

#[test]
fn all_stages_use_selected_weight_and_full_inertial_mass() {
    let h = 0.25;
    // Initially at rest, the axial oscillator satisfies u'' = F/8 - 4u.
    // Below are the one-step coefficients of h² F/8 and h F/8.
    let q = 4. * h * h;
    for (initial, force) in cases() {
        for (method, displacement, speed) in [
            (ExplicitMethod::Euler, 0., 1.),
            (ExplicitMethod::SemiImplicit, 1., 1.),
            (ExplicitMethod::Heun, 0.5, 1.),
            (ExplicitMethod::RungeKutta, 0.5 - q / 24., 1. - q / 6.),
        ] {
            let mut mesh = initial.clone();
            mesh.step_with(h, method).unwrap();
            let tip = mesh.node(1).unwrap();
            near(tip.velocity, Vec3::X * (speed * h * force / 8.));
            near(
                tip.position,
                Vec3::X * (1. + displacement * h * h * force / 8.),
            );
            assert_eq!(tip.mass, 8.);
        }
        for chrono in [false, true] {
            let mut mesh = initial.clone();
            if chrono {
                mesh.step_chrono_implicit(h).unwrap();
            } else {
                mesh.step_implicit(h).unwrap();
            }
            let velocity = Vec3::X * (h * force / (8. + h * h * 32.));
            near(mesh.node(1).unwrap().velocity, velocity);
            near(mesh.node(1).unwrap().position, Vec3::X + velocity * h);
        }
    }
}

#[test]
fn small_gravity_contributions_survive_a_large_bar_and_point_mass_edits() {
    let mut mesh = patch(2_f64.powi(61));
    mesh.set_automatic_gravity(true);
    for point in [5., 0., 2.] {
        mesh.set_point_mass(1, point).unwrap();
        // Rounding erases both smaller masses from the inertial total.
        // The 1 kg tetrahedral share still contributes to weight.
        assert_eq!(mesh.node(1).unwrap().mass, 2_f64.powi(60));
        mesh.solve_static().unwrap();
        let force = 4. - (point + 1.);
        near(mesh.node(1).unwrap().position, Vec3::X * (1. + force / 32.));
    }
}

#[test]
fn disabling_mesh_weight_keeps_gravity_on_the_attached_body() {
    let mut mesh = Mesh::new(-Vec3::Z * 8.);
    mesh.set_automatic_gravity(false);
    let node = mesh.add_node_with_mass(Vec3::ZERO, false, 2.).unwrap();
    let mut bodies = [DynamicBody {
        body: StaticBody {
            frame: Frame::IDENTITY,
            mass: 6.,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
        },
        inertia: Vec3::new(1., 1., 1.),
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }];
    let link = FrameLink {
        node,
        frame: Frame::IDENTITY,
        axes: [true; 3],
    };
    let forces = mesh
        .step_chrono_bodies(0.125, &mut bodies, &[(0, link)])
        .unwrap();
    // The body contributes all 48 N of weight. The coupled mass is 8 kg.
    near(forces[0], -Vec3::Z * 12.);
    near(mesh.node(node).unwrap().velocity, -Vec3::Z * 0.75);
    near(bodies[0].velocity, -Vec3::Z * 0.75);
    near(
        bodies[0].body.frame.position,
        mesh.node(node).unwrap().position,
    );
}
