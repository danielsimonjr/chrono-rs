//! Compare every ChCollisionSystemBullet::Visualize edge in emission order.
use chrono_rs::{
    geometry::{Capsule, Cuboid, Cylinder},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System, VIS_SHAPES},
};

#[test]
fn primitive_wireframes() {
    let mut count = 0;
    let mut peak = 0f64;
    for row in include_str!("primitive-debug.csv").lines() {
        let fields: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        let mut world = System::default();
        assert!(world.set_nsc(Some(Nsc::default())));
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.collision_envelope = 0.;
        if fields[1] == 1. {
            body.fixed = true;
            body.position = Vec3::new(1.25, -0.75, 2.5);
            body.orientation = Quat::new(0.8, 0.36, 0.48, 0.);
            body.collision_envelope = 0.015;
        }
        match fields[0] as usize {
            0 => body.radius = 0.37,
            1 => {
                body.cuboid = Cuboid::new(Vec3::new(0.74, 0.52, 1.24));
                body.mesh_box_margin = 0.005;
            }
            2 => body.capsule = Capsule::new(0.37, 1.24),
            3 => {
                body.cylinder = Cylinder::new(0.37, 1.24);
                body.mesh_cylinder_margin = 0.005;
            }
            _ => unreachable!(),
        }
        world.add_body(body);
        let lines = world.collision_lines(VIS_SHAPES, 1.).unwrap();
        assert_eq!(lines.len(), fields[2] as usize);
        assert_eq!(fields.len(), 3 + 9 * lines.len());
        count += lines.len();
        for (line, reference) in lines.iter().zip(fields[3..].as_chunks::<9>().0) {
            assert_eq!(line.color, Vec3::new(1., 1., 1.));
            for (v, p) in [line.from, line.to, line.color]
                .iter()
                .zip(reference.as_chunks::<3>().0)
            {
                let error = (*v - Vec3::new(p[0], p[1], p[2])).norm();
                assert!(error <= 5e-7, "case {:?}, {v:?} vs {p:?}", &fields[..2]);
                peak = peak.max(error);
            }
        }
    }
    assert_eq!(count, 792);
    eprintln!("{count} primitive lines, peak error {peak}");
}
