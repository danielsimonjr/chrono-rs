//! Impulses and world reactions for an implicit Euler step with body-local links.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{DynamicBody, FrameLink, StaticBody},
};

const DT: f64 = 0.125;
// Local X, Y and Z map to world Y, Z and X respectively.
const CYCLE: Quat = Quat::new(0.5, 0.5, 0.5, 0.5);
const CENTER: FrameLink = FrameLink {
    node: 0,
    frame: Frame::IDENTITY,
    axes: [true; 3],
};
type Attachment = (usize, FrameLink);

fn body(mass: f64, position: Vec3) -> DynamicBody {
    DynamicBody {
        body: StaticBody {
            frame: Frame::new(position, CYCLE),
            mass,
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

fn shared_point() -> (Mesh, [DynamicBody; 2], [Attachment; 2]) {
    let p = Vec3::new(-2., 1., 0.25);
    let mut mesh = Mesh::new(-Vec3::Z * 6.);
    mesh.add_node_with_mass(p, false, 1.).unwrap();
    mesh.set_velocity(0, Vec3::new(1., 2., -1.)).unwrap();
    mesh.set_load(0, Vec3::new(1., -2., 4.)).unwrap();
    let mut a = body(2., p);
    a.velocity = Vec3::new(-1., 1., 0.);
    a.body.force = Vec3::new(2., 1., -3.);
    let mut b = body(5., p);
    b.body.frame.rotation = Quat::IDENTITY;
    b.velocity = Vec3::new(0., -1., 1.);
    b.body.force = Vec3::new(-3., 1., -1.);
    (mesh, [a, b], [(1, CENTER), (0, CENTER)])
}

#[test]
fn two_bodies_and_a_single_node_share_momentum_and_keep_link_order() {
    let (mut mesh, mut bodies, links) = shared_point();
    // The external loads cancel except for gravity. The 8 kg system
    // starts with (-1,-1,4) kg m/s, so its common speed is known.
    let initial = Vec3::new(-1., -1., 4.) / 8.;
    for (step, expected) in [
        [Vec3::new(2., -34., 19.), Vec3::new(-12., 19., -11.)],
        [bodies[1].body.force, bodies[0].body.force],
    ]
    .into_iter()
    .enumerate()
    {
        let old = bodies;
        let point = *mesh.node(0).unwrap();
        let forces = mesh.step_chrono_bodies(DT, &mut bodies, &links).unwrap();
        assert_eq!(forces.len(), 2);
        assert_eq!(mesh.time(), (step + 1) as f64 * DT);
        let speed = initial + mesh.gravity * mesh.time();
        let node = mesh.node(0).unwrap();
        close(node.velocity, speed);
        close(node.position, point.position + speed * DT);
        let mut net = point.load + mesh.gravity * point.mass;
        for ((&(id, _), force), target) in links.iter().zip(forces).zip(expected) {
            close(force, target);
            let b = bodies[id];
            close(b.velocity, speed);
            close(b.body.frame.position, node.position);
            close(b.angular_velocity, Vec3::ZERO);
            let applied = old[id].body.force + mesh.gravity * b.body.mass;
            close(
                (b.velocity - old[id].velocity) * b.body.mass,
                (applied - force) * DT,
            );
            net += force;
        }
        close((speed - point.velocity) * point.mass, net * DT);
    }
}

#[test]
fn sliding_point_impulse_balances_translation_and_rotation_in_the_incoming_frame() {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::Y, false, 2.).unwrap();
    let incoming = Vec3::new(1., -1., 1.);
    mesh.set_velocity(0, incoming).unwrap();
    let mut bodies = [body(2., Vec3::ZERO)];
    // The node is one metre from the centre along a free direction.
    // Link-local X maps to body Y and thus to incoming world Z.
    let slider = FrameLink {
        frame: Frame::new(Vec3::ZERO, CYCLE),
        axes: [true, false, false],
        ..CENTER
    };
    let forces = mesh
        .step_chrono_bodies(DT, &mut bodies, &[(0, slider)])
        .unwrap();
    // The inverse effective mass is 1/2 + 1/2 + 1²/4 = 5/4 (world X is local Z).
    let impulse = -Vec3::Z * (4. / 5.);
    close(forces[0] * DT, impulse);
    let v = mesh.node(0).unwrap().velocity;
    let b = bodies[0];
    close(v, incoming + impulse / 2.);
    close(b.velocity, -impulse / 2.);
    close(b.angular_velocity, Vec3::Z / 5.);
    let spin = CYCLE.rotate(b.angular_velocity * b.inertia.z);
    close(Vec3::Y.cross((v - incoming) * 2.) + spin, Vec3::ZERO);
}

#[test]
fn recovery_speed_is_clamped_independently_along_each_local_axis() {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::ZERO, false, 1.).unwrap();
    let mut bodies = [body(3., Vec3::ZERO)];
    // The current node lies at the COM, so the angular lever is zero.
    let mut link = CENTER;
    link.frame.position = Vec3::new(-0.25, 0.25, -0.03125);
    let forces = mesh
        .step_chrono_bodies(DT, &mut bodies, &[(0, link)])
        .unwrap();
    let relative = CYCLE.rotate(Vec3::new(-0.6, 0.6, -0.25));
    close(mesh.node(0).unwrap().velocity, relative * 0.75);
    close(bodies[0].velocity, relative * -0.25);
    close(bodies[0].angular_velocity, Vec3::ZERO);
    close(forces[0] * DT, relative * 0.75);
}

#[test]
fn a_body_attached_to_a_damped_bar_shares_the_implicit_tangent() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_bar(1, 0, 1., 2., 16., 0.25).unwrap();
    mesh.set_velocity(0, Vec3::X).unwrap();
    let mut b = body(2., Vec3::X);
    b.velocity = Vec3::X;
    b.body.force = -Vec3::X * 5.;
    let mut bodies = [b];
    let forces = mesh
        .step_chrono_bodies(DT, &mut bodies, &[(0, CENTER)])
        .unwrap();
    // With M=3, c=4, k=16, v' = (3 + dt*(-5 - 4))/(3 + 4dt + 16dt²).
    close(mesh.node(0).unwrap().velocity, Vec3::X * 0.5);
    close(bodies[0].velocity, Vec3::X * 0.5);
    close(bodies[0].body.frame.position, Vec3::X * 1.0625);
    close(forces[0], Vec3::X * 3.);
}

#[test]
fn free_flight_uses_world_loads_and_local_gyroscopic_acceleration() {
    let mut mesh = Mesh::new(-Vec3::Z * 6.);
    let mut b = body(2., Vec3::Y);
    b.body.force = Vec3::new(4., -6., 8.);
    b.body.torque = Vec3::new(6., 2., -3.);
    b.velocity = Vec3::new(-1., 2., 0.5);
    b.angular_velocity = Vec3::new(1., -2., 3.);
    let mut bodies = [b];
    assert!(mesh
        .step_chrono_bodies(DT, &mut bodies, &[])
        .unwrap()
        .is_empty());
    let v = b.velocity + Vec3::new(2., -3., -2.) * DT;
    // Local torque is (2,-3,6) and ω × Iω is (-6,-6,-2).
    let w = b.angular_velocity + Vec3::new(4., 1., 2.) * DT;
    let next = bodies[0];
    close(next.velocity, v);
    close(next.angular_velocity, w);
    close(next.body.frame.position, Vec3::Y + v * DT);
    let rotation = CYCLE * Quat::from_axis_angle(w, w.norm() * DT);
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        close(next.body.frame.rotation.rotate(axis), rotation.rotate(axis));
    }
    assert_eq!(mesh.time(), DT);
}

#[test]
fn collapse_at_the_end_of_a_step_rolls_back_the_whole_system() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_bar(1, 0, 1., 2., 64., 0.).unwrap();
    let mut bodies = [body(2., Vec3::X), body(1., Vec3::Y)];
    bodies[1].velocity = Vec3::Z;
    // M + k dt² = 4. A -32 N s impulse puts the tip at the anchor.
    bodies[0].body.force = Vec3::X * -256.;
    let before = bodies;
    assert!(mesh
        .step_chrono_bodies(DT, &mut bodies, &[(0, CENTER)])
        .is_err());
    assert_eq!(bodies, before);
    assert_eq!(mesh.time(), 0.);
    assert_eq!(mesh.node(0).unwrap().position, Vec3::X);
    assert_eq!(mesh.node(0).unwrap().velocity, Vec3::ZERO);
}

#[test]
fn invalid_step_preserves_the_node_clock_and_both_body_states() {
    let (mut mesh, mut bodies, links) = shared_point();
    bodies[0].body.frame.rotation = Quat::new(2., 0., 0., 0.);
    let mut reject = |dt, bodies: &mut [DynamicBody], links: &[Attachment]| {
        let before = bodies.to_vec();
        let old = *mesh.node(0).unwrap();
        assert!(mesh.step_chrono_bodies(dt, bodies, links).is_err());
        assert_eq!(&*bodies, before.as_slice());
        assert_eq!(mesh.time(), 0.);
        let now = mesh.node(0).unwrap();
        assert_eq!(
            (now.position, now.velocity, now.load),
            (old.position, old.velocity, old.load)
        );
    };
    reject(DT, &mut [], &[]);
    for inertia in [0., -2., f64::INFINITY] {
        let mut bad = bodies;
        bad[1].inertia.y = inertia;
        reject(DT, &mut bad, &links);
    }
    let mut bad = bodies;
    bad[1].angular_velocity.z = f64::INFINITY;
    reject(DT, &mut bad, &links);
    reject(DT, &mut bodies, &[(0, CENTER), (2, CENTER)]);
    reject(DT, &mut bodies, &[links[0], links[1], links[0]]);
    reject(0., &mut bodies, &links);
    reject(f64::NAN, &mut bodies, &links);
    mesh.step_chrono_bodies(DT, &mut bodies, &links).unwrap();
    assert_eq!(mesh.time(), DT);
}
