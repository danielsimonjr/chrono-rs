//! Replay the CPU extraction of utest_DEM_meshrolling in user units.
use chrono_rs::{
    dem::{Dem, Friction, Mesh},
    math::{Frame, Vec3},
    surface::TriangleMesh,
};

const DT: f64 = 1e-4;
fn scene() -> Dem {
    let extent = Vec3::new(10., 10., 5.);
    // A sphere of density 6 and radius 1/2 has mass pi, not the mesh mass.
    let mut sim = Dem::new(
        0.5,
        std::f64::consts::PI,
        1e11,
        1e4,
        -980. * Vec3::Z,
        -extent,
        extent,
    )
    .unwrap();
    let facet = TriangleMesh::new(
        vec![
            Vec3::new(-5., -5., 0.),
            Vec3::new(5., -5., 0.),
            Vec3::new(5., 5., 0.),
        ],
        vec![[0, 1, 2]],
    )
    .unwrap();
    sim.add_mesh(Mesh {
        surface: facet.into(),
        frame: Frame::IDENTITY,
        mass: 100.,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    })
    .unwrap();
    sim.add_particle(Vec3::new(1., -1., 0.5), Vec3::X).unwrap();
    assert!(sim.set_multi_step_friction(Friction {
        coefficient: 0.2,
        stiffness: 1e7,
        damping: 1e4
    }));
    sim
}

#[test]
fn rolls_on_one_facet_until_the_chrono_energy_cutoff() {
    let mut sim = scene();
    assert!(sim.set_mesh_rolling_resistance(Some(0.0008)));
    assert!(sim.set_rolling_resistance(0., 0.2));
    let mut step = 0;
    let mut settled = None;
    for row in include_str!("dem-mesh-rolling.csv").lines() {
        let values: Vec<f64> = row.split(',').map(|s| s.parse().unwrap()).collect();
        let mut energy = 0.;
        while step < values[0] as usize {
            sim.step(DT).unwrap();
            step += 1;
            // Keep upstream's diagnostic mass=100 and inertia=10.
            energy = 50. * sim.particles()[0].velocity.norm_squared()
                + 5. * sim.angular_velocity(0).unwrap().norm_squared();
            if step > 1000 && energy < 1e-3 {
                settled.get_or_insert(step);
            }
            if step == 5000 {
                sim = Dem::from_checkpoint(&sim.checkpoint().unwrap()).unwrap();
            }
        }
        let particle = sim.particles()[0];
        let p = particle.position;
        let v = particle.velocity;
        let w = sim.angular_velocity(0).unwrap();
        assert_eq!((w.x, w.z), (0., 0.));
        let actual = [
            step as f64,
            sim.time(),
            p.x,
            p.y,
            p.z,
            v.x,
            v.y,
            v.z,
            w.y,
            energy,
            -sim.mesh_forces()[0].z,
        ];
        assert_eq!(values.len(), actual.len());
        for (i, (x, y)) in actual.into_iter().zip(values).enumerate() {
            let tolerance = if i == 10 { 2e-6 } else { 1e-10 };
            assert!(
                (x - y).abs() < tolerance,
                "step {step} column {i}: {x} != {y}"
            );
        }
    }
    assert_eq!(settled, Some(12690));
    assert_eq!(step, 12690);
}

#[test]
fn an_explicit_zero_is_distinct_from_inheriting_wall_resistance() {
    let mut sim = scene();
    assert!(sim.set_rolling_resistance(0., 0.1));
    let inherited = sim.checkpoint().unwrap();
    assert!(sim.set_mesh_rolling_resistance(Some(0.)));
    let disabled = sim.checkpoint().unwrap();
    assert_ne!(disabled, inherited);
    for bad in [-1., f64::NAN, f64::INFINITY] {
        assert!(!sim.set_mesh_rolling_resistance(Some(bad)));
        assert_eq!(sim.checkpoint().unwrap(), disabled);
    }
    sim = Dem::from_checkpoint(&disabled).unwrap();
    let mut other = sim.clone();
    assert!(other.set_mesh_rolling_resistance(None));
    assert_eq!(other.checkpoint().unwrap(), inherited);
    for _ in 0..3 {
        sim.step(DT).unwrap();
        other.step(DT).unwrap();
    }
    assert!(sim.angular_velocity(0).unwrap().y > other.angular_velocity(0).unwrap().y);
}
