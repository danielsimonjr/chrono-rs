//! Serial host replay of DEM mesh contact and rolling helpers in both
//! triangle orders. A checkpoint is taken while both contacts are active.
use chrono_rs::{
    dem::{Dem, Friction, Mesh},
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::f64::consts::PI;
const DT: f64 = 1e-4;
fn scene(reverse: bool) -> Dem {
    let extent = Vec3::new(10., 10., 5.);
    let mut sim = Dem::new(0.5, PI, 1e11, 1e4, -980. * Vec3::Z, -extent, extent).unwrap();
    let mut faces = vec![[0, 1, 2], [1, 0, 3]];
    if reverse {
        faces.reverse();
    }
    let surface = TriangleMesh::new(
        vec![
            Vec3::new(0.25, -4., 0.),
            Vec3::new(0.25, 4., 0.),
            Vec3::new(-3.75, 0., 0.),
            Vec3::new(4.25, 0., 0.),
        ],
        faces,
    )
    .unwrap();
    sim.add_mesh(Mesh {
        surface: surface.into(),
        frame: Frame::IDENTITY,
        mass: 100.,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    })
    .unwrap();
    sim.add_particle(0.5 * Vec3::Z, Vec3::X).unwrap();
    assert!(sim.set_multi_step_friction(Friction {
        coefficient: 0.2,
        stiffness: 1e7,
        damping: 1e4
    }));
    assert!(sim.set_mesh_rolling_resistance(Some(0.0008)));
    sim
}
fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn shared_spring_transition_and_angular_decay() {
    let mut rows = include_str!("dem-mesh-seam.csv").lines();
    for scene_id in 0..2 {
        let mut sim = scene(scene_id == 1);
        let mut step = 0;
        let mut stopped = None;
        let mut shared = 0;
        while step < 12690 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            let goal = row[1] as usize;
            assert!(goal > step && goal <= 12690);
            let mut actual = vec![];
            while step < goal {
                step += 1;
                let contacts = sim.mesh_contacts(0, 0).unwrap();
                if contacts.len() == 2 {
                    shared += 1;
                }
                let before = sim.angular_velocity(0).unwrap();
                sim.step(DT).unwrap();
                let p = sim.particle(0).unwrap();
                let w = sim.angular_velocity(0).unwrap();
                let test_ke = 50. * p.velocity.norm_squared() + 5. * w.norm_squared();
                if step > 1000 && test_ke < 1e-3 {
                    stopped.get_or_insert(step);
                }
                if step == goal {
                    actual.extend([scene_id as f64, step as f64, sim.time()]);
                    for v in [p.position, p.velocity, w] {
                        actual.extend(xyz(v));
                    }
                    actual.extend([sim.particles_kinetic_energy().unwrap(), test_ke]);
                    for v in [
                        sim.mesh_forces()[0],
                        sim.mesh_torques()[0],
                        (w - before) * (0.1 * PI / DT),
                    ] {
                        actual.extend(xyz(v));
                    }
                    actual.push(contacts.len() as f64);
                    for c in contacts {
                        actual.extend([c.face as f64, c.overlap]);
                        actual.extend(xyz(c.point));
                        actual.extend(xyz(c.normal));
                    }
                }
                if step == 4140 {
                    let bytes = sim.checkpoint().unwrap();
                    assert_eq!(sim.mesh_contacts(0, 0).unwrap().len(), 2);
                    assert_eq!(bytes, sim.checkpoint().unwrap());
                    sim = Dem::from_checkpoint(&bytes).unwrap();
                }
            }
            assert_eq!(actual.len(), row.len());
            for (i, (a, b)) in actual.into_iter().zip(row).enumerate() {
                let tol = if (14..23).contains(&i) { 2e-6 } else { 1e-10 };
                assert!(
                    (a - b).abs() < tol,
                    "{scene_id} {step} column {i}: {a} vs {b}"
                );
            }
        }
        assert_eq!(shared, 116);
        assert_eq!(stopped, Some(12690));
    }
    assert!(rows.next().is_none());
}

#[test]
fn energy_uses_particle_masses_and_world_contact_uses_mesh_origin() {
    let mut sim = scene(false);
    assert!(sim.mesh_contacts(1, 0).is_none());
    assert!(sim.mesh_contacts(0, 1).is_none());
    assert!(sim.mesh_contacts(0, 0).unwrap().is_empty());
    sim.add_particle(Vec3::X * 2., 2. * Vec3::Y).unwrap();
    assert!(sim.set_angular_velocity(1, 3. * Vec3::Z));
    assert!((sim.particles_kinetic_energy().unwrap() - PI * (2.5 + 0.45)).abs() < 1e-12);
    let frame = Frame {
        position: Vec3::Z * 0.125,
        ..Frame::IDENTITY
    };
    assert!(sim.set_mesh_motion(0, frame, Vec3::ZERO, Vec3::ZERO));
    let contacts = sim.mesh_contacts(0, 0).unwrap();
    assert_eq!(contacts[0].point, frame.position);
    assert_eq!(contacts[0].normal, Vec3::Z);
    assert_eq!(contacts[0].overlap, 0.125);
}
