//! Two supported bodies coupled through an axial bar between their first tips.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{FrameLink, StaticBody},
};

#[test]
fn coupled_static_bodies_match_chrono_under_successive_loads() {
    const TOL: f64 = 1e-10;
    // Rotating the converged multipliers into the final world frame leaves
    // a 2.75e-9 N imbalance on the loaded body in Chrono trial 2.
    const REACTION_TOL: f64 = 3e-9;
    let balanced = |v: Vec3| [v.x, v.y, v.z].into_iter().all(|x| x.abs() <= TOL);
    let mut mesh = Mesh::new(Vec3::ZERO);
    let mut links = Vec::new();
    let mut bodies = [Vec3::ZERO, Vec3::X * 3.].map(|origin| StaticBody {
        frame: Frame::new(origin + Vec3::Z, Quat::IDENTITY),
        mass: 1.,
        force: Vec3::ZERO,
        torque: Vec3::ZERO,
    });
    for (body_id, body) in bodies.iter().enumerate() {
        for offset in [Vec3::ZERO, Vec3::X, Vec3::Y] {
            let base = body.frame.transform_point(offset) - Vec3::Z;
            let ids = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
                .map(|p| mesh.add_node(base + p, p != Vec3::Z).unwrap());
            mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
            links.push((
                body_id,
                FrameLink {
                    node: ids[3],
                    frame: Frame::new(offset, Quat::IDENTITY),
                    axes: [true; 3],
                },
            ));
        }
    }
    mesh.add_bar(3, 15, 0.25, 16., 400., 0.).unwrap();
    let mut rows = include_str!("fea-static-bodies.csv").lines();
    for trial in 1..=6 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 73);
        assert_eq!(row[0], trial as f64);
        let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let check = |column: usize, value: Vec3, tol: f64| {
            let expected = xyz(column);
            assert!(
                (value - expected).norm() < tol,
                "trial {trial}, column {column}: {value:?} vs {expected:?}"
            );
        };
        bodies[0].force = xyz(1);
        let (count, reactions) = mesh
            .solve_static_bodies(&mut bodies, &links, 100, TOL)
            .unwrap();
        // The C++ stopping test used the previous attachment Jacobian.
        // Check the reported world forces to identify the affected trials.
        let residual = xyz(1) - xyz(29) - xyz(32) - xyz(35);
        let extra = !balanced(residual);
        assert_eq!(extra, matches!(trial, 2 | 5));
        assert_eq!(
            count,
            row[72] as usize + usize::from(extra),
            "trial {trial}"
        );
        assert_eq!(reactions.len(), 6);
        assert_eq!(mesh.time(), 0.);

        // The bar transmits equal and opposite forces between the two assemblies.
        let span = mesh.node(15).unwrap().position - mesh.node(3).unwrap().position;
        let tension = span.normalized() * ((span.norm() - 3.) * 100. / 3.);
        for (id, body) in bodies.iter().enumerate() {
            let start = 4 + 34 * id;
            let rotation = body.frame.rotation;
            check(start, body.frame.position, TOL);
            let sign = if rotation.w * row[start + 3] < 0. {
                -1.
            } else {
                1.
            };
            assert!((rotation.w * sign - row[start + 3]).abs() < TOL);
            check(start + 4, rotation.vector() * sign, TOL);
            let mut force = body.force;
            let mut moment = Vec3::ZERO;
            for i in 0..3 {
                let index = 3 * id + i;
                let link = &links[index].1;
                let tip = mesh.node(link.node).unwrap();
                let arm = rotation.rotate(link.frame.position);
                let reaction = reactions[index];
                check(start + 7 + 3 * i, tip.position, TOL);
                check(
                    start + 16 + 3 * i,
                    rotation.conjugate().rotate(reaction),
                    REACTION_TOL,
                );
                check(start + 25 + 3 * i, reaction, REACTION_TOL);
                assert_eq!(tip.velocity, Vec3::ZERO);
                assert!((tip.position - body.frame.position - arm).norm() < 2. * TOL);
                let bar = match link.node {
                    3 => tension,
                    15 => -tension,
                    _ => Vec3::ZERO,
                };
                let internal = mesh.tetra_corotated(index).unwrap().forces[3];
                assert!(balanced(internal + bar + reaction));
                force -= reaction;
                moment -= arm.cross(reaction);
            }
            assert!(balanced(force), "trial {trial}, body {id}: {force:?}");
            assert!(balanced(moment), "trial {trial}, body {id}: {moment:?}");
        }
    }
    assert!(rows.next().is_none());
}
