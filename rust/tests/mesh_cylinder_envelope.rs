//! Physical support of a cylinder above a swept triangle sheet.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};

const E: f64 = 1. / 256.;
const R: f64 = 0.25;
const HALF: f64 = 0.1875;
const MARGIN: f64 = 5. / 512.;
const TOL: f64 = 1e-7;

#[test]
fn mesh_sweep_and_envelope_preserve_cap_barrel_and_rounded_rim_witnesses() {
    let face = TriangleMesh::from_obj("v -4 -4 0\nv 4 -4 0\nv 0 4 0\nf 1 2 3").unwrap();
    let mut sheet = Body::new(1., Vec3::ZERO).unwrap();
    sheet.mesh = Some(CollisionMesh::new(face).unwrap());
    sheet.fixed = true;
    // The tilted axis is (4/5, 0, 3/5). Shrinking both core dimensions by
    // m and adding a sphere of radius m reduces vertical support by 2m/5.
    let tilted = Quat::new(2., 0., 1., 0.).normalized();
    let parallel = Quat::new(0.5, 0.5, 0.5, 0.5);
    let sweep = 4. * E;
    sheet.mesh_sweep_radius = sweep;
    sheet.collision_envelope = E / 2.;
    for (rotation, support) in [
        (Quat::IDENTITY, HALF),
        (parallel, R),
        (tilted, (4. * R + 3. * HALF) / 5.),
    ] {
        for margin in [0., MARGIN] {
            let inset = if rotation == tilted { 0.4 * margin } else { 0. };
            for gap in [-E, E] {
                let center = (support - inset + sweep + gap) * Vec3::Z;
                let mut cylinder = Body::cylinder(2., center, R, 2. * HALF).unwrap();
                cylinder.orientation = rotation;
                cylinder.mesh_cylinder_margin = margin;
                cylinder.collision_envelope = 1.5 * E;
                let frame = Frame::new(center, rotation);
                let mut world = System::new(Vec3::ZERO);
                // This test checks the analytic contact path, not the Bullet default.
                world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
                world.add_body(sheet.clone());
                world.add_body(cylinder);
                for solver in [
                    None,
                    Some(Solver::Psor),
                    Some(Solver::BarzilaiBorweinContact),
                ] {
                    world.joint_solver = solver.unwrap_or(Solver::Psor);
                    assert!(world.set_nsc(solver.map(|_| Nsc::default())));
                    let hits = world.contacts().unwrap();
                    if gap > 0. && solver.is_none() {
                        assert!(hits.is_empty());
                        continue;
                    }
                    assert!(!hits.is_empty(), "{rotation:?} {margin} {gap} {solver:?}");
                    for hit in hits {
                        let c = hit.contact;
                        assert!((c.normal - Vec3::Z).norm() < TOL, "{c:?}");
                        assert!((c.depth - gap).abs() < TOL, "{c:?}");
                        assert!((c.point_a.z - sweep).abs() < TOL, "{c:?}");
                        assert!((c.point_b - c.point_a - c.depth * c.normal).norm() < TOL);
                        let p = frame.inverse_transform_point(c.point_b);
                        let radial = p.x.hypot(p.y);
                        if rotation == tilted {
                            assert!((radial - (R - margin / 5.)).abs() < TOL, "{p:?}");
                            assert!((p.z + HALF - inset).abs() < TOL, "{p:?}");
                        } else if rotation == parallel {
                            assert!((radial - R).abs() < TOL, "{p:?}");
                            assert!(p.z.abs() <= HALF - margin + TOL, "{p:?}");
                        } else {
                            assert!((p.z + HALF).abs() < TOL, "{p:?}");
                            assert!(radial <= R - margin + TOL, "{p:?}");
                        }
                    }
                }
            }
        }
    }
}
