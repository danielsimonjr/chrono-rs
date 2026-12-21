//! Two moving bodies supported by tetrahedra and coupled by one axial bar.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{DynamicBody, FrameLink, StaticBody},
};

#[test]
fn coupled_body_motion_and_node_reactions_match_chrono() {
    const DT: f64 = 1. / 128.;
    let mut mesh = Mesh::new(Vec3::ZERO);
    mesh.set_corotated(true);
    let mut links = Vec::new();
    let mut bodies = [Vec3::ZERO, Vec3::X * 3.].map(|origin| DynamicBody {
        body: StaticBody {
            frame: Frame::new(origin + Vec3::Z, Quat::IDENTITY),
            mass: 2.,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
        },
        inertia: Vec3::new(1., 2., 3.),
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    });
    bodies[0].body.force = Vec3::new(1., 2., -0.5);
    for (id, body) in bodies.iter().enumerate() {
        for offset in [Vec3::ZERO, Vec3::X, Vec3::Y] {
            let base = body.body.frame.transform_point(offset) - Vec3::Z;
            let ids = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
                .map(|p| mesh.add_node(base + p, p != Vec3::Z).unwrap());
            mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
            links.push((
                id,
                FrameLink {
                    node: ids[3],
                    frame: Frame::new(offset, Quat::IDENTITY),
                    axes: [true; 3],
                },
            ));
        }
    }
    mesh.add_bar(3, 15, 0.25, 16., 400., 0.).unwrap();
    let off_diagonal = [Vec3::ZERO, Vec3::new(0.01, -0.02, 0.015)];
    let mut rows = include_str!("fea-dynamic-bodies.csv").lines();
    for step in 1..=32 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 100);
        assert_eq!(row[0], step as f64);
        let check = |column: usize, value: Vec3, tolerance: f64| {
            let expected = Vec3::new(row[column], row[column + 1], row[column + 2]);
            assert!(
                (value - expected).norm() < tolerance,
                "step {step}, column {column}: {value:?} vs {expected:?}"
            );
        };
        let incoming = bodies;
        let arms = links
            .iter()
            .map(|(id, link)| {
                incoming[*id]
                    .body
                    .frame
                    .inverse_transform_point(mesh.node(link.node).unwrap().position)
            })
            .collect::<Vec<_>>();
        let reactions = mesh
            .step_chrono_bodies_with_inertia_xy(DT, &mut bodies, &links, &off_diagonal)
            .unwrap();
        assert_eq!(mesh.time(), row[1]);
        assert_eq!(reactions.len(), 6);
        for (id, body) in bodies.iter().enumerate() {
            let start = 2 + 49 * id;
            let frame = body.body.frame;
            check(start, frame.position, 1e-11);
            assert!((frame.rotation.w - row[start + 3]).abs() < 1e-11);
            check(start + 4, frame.rotation.vector(), 1e-11);
            check(start + 7, body.velocity, 1e-10);
            check(start + 10, body.angular_velocity, 1e-10);

            // Both bodies receive impulses from their links. Only A has a direct load.
            let prior = incoming[id];
            let omega = prior.angular_velocity;
            // SetInertiaXY supplies the signed xy, xz and yz tensor entries.
            let d = off_diagonal[id];
            let momentum = |w: Vec3| {
                Vec3::new(
                    w.x + d.x * w.y + d.y * w.z,
                    d.x * w.x + 2. * w.y + d.z * w.z,
                    d.y * w.x + d.z * w.y + 3. * w.z,
                )
            };
            let mut force = prior.body.force;
            let mut moment = -omega.cross(momentum(omega));
            for i in 0..3 {
                let index = id * 3 + i;
                let tip = mesh.node(links[index].1.node).unwrap();
                let reaction = reactions[index];
                let local = prior.body.frame.rotation.conjugate().rotate(reaction);
                check(start + 13 + 3 * i, tip.position, 1e-11);
                check(start + 22 + 3 * i, tip.velocity, 1e-10);
                check(start + 31 + 3 * i, local, 1e-9);
                check(start + 40 + 3 * i, reaction, 1e-9);
                force -= reaction;
                moment -= arms[index].cross(local);
            }
            assert!(((body.velocity - prior.velocity) * 2. - force * DT).norm() < 1e-12);
            assert!((momentum(body.angular_velocity - omega) - moment * DT).norm() < 1e-12);
        }
    }
    assert!(bodies[1].velocity.norm() > 0.);
    assert!(rows.next().is_none());
}
