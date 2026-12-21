//! Three corotated tetrahedral supports attached to one free ChBody.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::{FrameLink, StaticBody},
};

#[test]
fn body_pose_and_attachment_reactions_match_chrono_under_successive_loads() {
    const TOL: f64 = 1e-10;
    let offsets = [Vec3::ZERO, Vec3::X, Vec3::Y];
    let mut mesh = Mesh::new(Vec3::ZERO);
    for offset in offsets {
        let ids = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
            .map(|p| mesh.add_node(offset + p, p != Vec3::Z).unwrap());
        mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
    }
    let mut body = StaticBody {
        frame: Frame::new(Vec3::Z, Quat::IDENTITY),
        mass: 1.,
        force: Vec3::ZERO,
        torque: Vec3::ZERO,
    };
    let links = [0, 1, 2].map(|i| FrameLink {
        node: 4 * i + 3,
        frame: Frame::new(offsets[i], Quat::IDENTITY),
        axes: [true; 3],
    });
    let mut rows = include_str!("fea-static-body.csv").lines();
    for trial in 1..=6 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|x| x.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 39);
        assert_eq!(row[0], trial as f64);
        let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let check = |column: usize, value: Vec3, tol: f64| {
            let expected = xyz(column);
            assert!(
                (value - expected).norm() < tol,
                "trial {trial}, column {column}: {value:?} vs {expected:?}"
            );
        };
        let load = xyz(1);
        body.force = load;
        let (count, reactions) = mesh.solve_static_body(&mut body, &links, 100, TOL).unwrap();
        assert_eq!(count as f64, row[38], "trial {trial}");
        assert_eq!(reactions.len(), 3);
        assert_eq!(mesh.time(), 0.);
        check(4, body.frame.position, TOL);
        let rotation = body.frame.rotation;
        let sign = if rotation.w * row[7] < 0. { -1. } else { 1. };
        assert!((rotation.w * sign - row[7]).abs() < TOL);
        check(8, rotation.vector() * sign, TOL);

        // Report forces on the tips. The body sees the opposite forces at
        // the rotated attachment offsets, with the applied load at its COM.
        let mut force = load;
        let mut moment = Vec3::ZERO;
        for (i, link) in links.iter().enumerate() {
            let tip = mesh.node(link.node).unwrap();
            let arm = rotation.rotate(offsets[i]);
            let reaction = reactions[i];
            check(11 + 3 * i, tip.position, TOL);
            check(20 + 3 * i, rotation.conjugate().rotate(reaction), 1e-9);
            check(29 + 3 * i, reaction, 1e-9);
            assert_eq!(tip.velocity, Vec3::ZERO);
            assert!((tip.position - body.frame.position - arm).norm() < 2. * TOL);
            let internal = mesh.tetra_corotated(i).unwrap().forces[3];
            assert!((internal + reaction).norm() < 2. * TOL);
            force -= reaction;
            moment -= arm.cross(reaction);
        }
        assert!(force.norm() < 2. * TOL, "trial {trial}: {force:?}");
        assert!(moment.norm() < 2. * TOL, "trial {trial}: {moment:?}");
    }
    assert!(rows.next().is_none());
}
