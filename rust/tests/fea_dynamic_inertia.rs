//! Coupled implicit steps with symmetric body-local inertia tensors.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{DynamicBody, FrameLink, StaticBody},
};

const DT: f64 = 0.125;
const CROSS: Vec3 = Vec3::new(0.01, -0.02, 0.015);
// Body X, Y and Z correspond to world Y, Z and X.
const CYCLE: Quat = Quat::new(0.5, 0.5, 0.5, 0.5);
const SLIDER: FrameLink = FrameLink {
    node: 0,
    frame: Frame::IDENTITY,
    axes: [false, true, false],
};

fn body() -> DynamicBody {
    DynamicBody {
        body: StaticBody {
            frame: Frame::new(Vec3::ZERO, CYCLE),
            mass: 2.,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
        },
        inertia: Vec3::new(2., 3., 4.),
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }
}

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn momentum(b: DynamicBody, cross: Vec3) -> Vec3 {
    let d = b.inertia;
    let w = b.angular_velocity;
    Vec3::new(
        Vec3::new(d.x, cross.x, cross.y).dot(w),
        Vec3::new(cross.x, d.y, cross.z).dot(w),
        Vec3::new(cross.y, cross.z, d.z).dot(w),
    )
}

#[test]
fn free_rotation_balances_local_angular_momentum_for_each_tensor() {
    let mut mesh = Mesh::default();
    let mut bodies = [body(), body()];
    bodies[0].angular_velocity = Vec3::new(1., -2., 3.);
    bodies[1].angular_velocity = Vec3::new(-0.5, 1., 2.);
    bodies[1].body.torque = Vec3::new(6., 2., -3.);
    let cross = [CROSS, Vec3::new(-0.25, 0.375, -0.125)];
    // Signed entries are ordered xy, xz, yz in each symmetric tensor.
    close(momentum(bodies[0], CROSS), Vec3::new(1.92, -5.945, 11.95));
    for step in 1..=4 {
        let old = bodies;
        let forces = mesh
            .step_chrono_bodies_with_inertia_xy(DT, &mut bodies, &[], &cross)
            .unwrap();
        assert!(forces.is_empty());
        assert_eq!(mesh.time(), step as f64 * DT);
        for id in 0..2 {
            let b = old[id];
            let rotation = b.body.frame.rotation;
            let h = momentum(b, cross[id]);
            let torque = rotation.conjugate().rotate(b.body.torque);
            let impulse = (torque - b.angular_velocity.cross(h)) * DT;
            close(momentum(bodies[id], cross[id]), h + impulse);
            let w = bodies[id].angular_velocity;
            let expected = rotation * Quat::from_axis_angle(w, w.norm() * DT);
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                close(
                    bodies[id].body.frame.rotation.rotate(axis),
                    expected.rotate(axis),
                );
            }
        }
    }
}

fn slider_mesh() -> Mesh {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::Y, false, 2.).unwrap();
    mesh.set_velocity(0, Vec3::Z).unwrap();
    mesh
}

#[test]
fn slider_impulse_about_local_z_also_changes_local_x_spin() {
    let mut mesh = slider_mesh();
    let mut bodies = [body()];
    let cross = Vec3::new(0., -1., 0.);
    let forces = mesh
        .step_chrono_bodies_with_inertia_xy(DT, &mut bodies, &[(0, SLIDER)], &[cross])
        .unwrap();
    // The XZ block [[2,-1],[-1,4]] has inverse [[4,1],[1,2]]/7.
    // With a unit lever the inverse effective mass is 1/2 + 1/2 + 2/7.
    let impulse = -Vec3::Z * (7. / 9.);
    assert_eq!(forces.len(), 1);
    close(forces[0] * DT, impulse);
    close(mesh.node(0).unwrap().velocity, Vec3::Z + impulse / 2.);
    close(bodies[0].velocity, -impulse / 2.);
    close(bodies[0].angular_velocity, Vec3::new(1., 0., 2.) / 9.);
    close(
        CYCLE.rotate(momentum(bodies[0], cross)),
        -Vec3::Y.cross(impulse),
    );
}

#[test]
fn invalid_tensor_or_count_leaves_mesh_and_all_bodies_unchanged() {
    let mut mesh = slider_mesh();
    let mut bodies = [body(), body()];
    bodies[0].body.frame.rotation = Quat::new(1., 1., 1., 1.);
    bodies[1].inertia = Vec3::new(2., 2., 2.);
    let before = bodies;
    let point = *mesh.node(0).unwrap();
    let links = [(0, SLIDER)];
    let mut reject = |entries: &[Vec3]| {
        assert!(mesh
            .step_chrono_bodies_with_inertia_xy(DT, &mut bodies, &links, entries)
            .is_err());
        assert_eq!(bodies, before);
        assert_eq!(mesh.time(), 0.);
        let node = mesh.node(0).unwrap();
        assert_eq!(
            (node.position, node.velocity, node.load),
            (point.position, point.velocity, point.load)
        );
    };
    reject(&[]);
    reject(&[CROSS]);
    reject(&[CROSS; 3]);
    for bad in [
        Vec3::new(0., f64::NAN, 0.),
        Vec3::new(f64::INFINITY, 0., 0.),
        Vec3::new(0., 0., 2.),   // singular YZ block
        Vec3::new(1., 1., -1.),  // zero determinant, all two-axis minors positive
        Vec3::new(1., 1., -1.5), // negative determinant
        Vec3::new(3., 3., 3.),   // positive determinant, two negative eigenvalues
    ] {
        reject(&[CROSS, bad]);
    }
    let mut control = slider_mesh();
    let mut original = before;
    let expected = control
        .step_chrono_bodies(DT, &mut original, &links)
        .unwrap();
    let forces = mesh
        .step_chrono_bodies_with_inertia_xy(DT, &mut bodies, &links, &[Vec3::ZERO; 2])
        .unwrap();
    assert_eq!(forces, expected);
    assert_eq!(bodies, original);
    assert_eq!(
        mesh.node(0).unwrap().velocity,
        control.node(0).unwrap().velocity
    );
}
