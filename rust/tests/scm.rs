//! Body contact with a deformable grid, including load and state rollback.
use chrono_rs::{
    math::Vec3,
    physics::{Body, ContactLoad, Error, Nsc, System},
    scm::{Grid, Material, Mesh, Stats},
    soil::{Soil, Stress},
};

fn soil() -> Soil {
    Soil {
        k_phi: 1000.,
        k_c: 100.,
        n: 1.,
        elastic: 10000.,
        damping: 20.,
        cohesion: 10.,
        friction_deg: 0.,
        janosi: 0.01,
    }
}

fn grid() -> Grid {
    Grid::new(Vec3::new(-0.1, -0.1, 0.), 3, 3, 0.1, soil()).unwrap()
}

fn skid() -> Body {
    Body::cuboid(2., Vec3::new(0.02, 0., 0.1), Vec3::new(0.4, 0.4, 0.4)).unwrap()
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

#[test]
fn a_disabled_body_does_not_reach_the_soil() {
    // SCMLoader casts its rays through the collision system, which drops a body after ChBody::EnableCollision(false).
    let mut world = System::default();
    let id = world.add_body(skid());
    let mut grid = grid();
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    assert!(world.set_collision_enabled(id, false));
    world.step(0.01).unwrap();
    assert_eq!(world.scm().unwrap().stats().hits, 0);
    assert_eq!(world.body(id).unwrap().velocity, Vec3::ZERO);
    assert!(world.set_collision_enabled(id, true));
    world.step(0.01).unwrap();
    assert_eq!(world.scm().unwrap().stats().hits, 9);
}

#[test]
fn patch_width_damping_and_weighted_traction_drive_the_body() {
    for nsc in [false, true] {
        let mut world = System::default();
        assert!(world.set_nsc(nsc.then_some(Nsc::default())));
        let mut body = skid();
        body.velocity = Vec3::new(0.3, 0.4, -0.5);
        let id = world.add_body(body.clone());
        let mut grid = grid();
        let material = Material {
            cohesion: 30.,
            friction_deg: 0.,
            janosi: 0.02,
            area_ratio: 0.25,
        };
        grid.add_body(id, None, Some(material)).unwrap();
        assert!(world.set_scm(Some(grid)));
        world.step(0.01).unwrap();

        // Perimeter / (2 * area) = 10/m. The unloading spring contributes
        // 2 cm of the 10 cm sinkage. Damping adds 10 Pa after yield.
        let grid = world.scm().unwrap();
        assert_eq!(
            grid.stats(),
            Stats {
                hits: 9,
                patches: 1,
                active: 9,
                // No active domain: every node is a candidate.
                ray_casts: grid.dimensions()[0] * grid.dimensions()[1],
            }
        );
        let cell = grid.node(0, 0).unwrap();
        near(cell.level, -0.1);
        near(cell.history.yield_pressure, 200.);
        near(cell.history.plastic_sinkage, 0.08);
        near(cell.history.shear_displacement, 0.005);
        near(cell.stress.elastic_sinkage, 0.02);
        near(cell.stress.plastic_flow, 8.);
        near(cell.stress.pressure, 210.);
        let tau = 0.75 * 10. * (1. - (-0.5f64).exp()) + 0.25 * 30. * (1. - (-0.25f64).exp());
        near(cell.stress.shear, tau);
        let force = Vec3::new(-0.6 * tau, -0.8 * tau, 210.) * 0.09;
        let actual = world.scm_load(id).unwrap();
        near((actual.force - force).norm(), 0.);
        near((actual.torque - (-body.position).cross(force)).norm(), 0.);
        near(
            (world.body(id).unwrap().velocity - body.velocity - force * 0.005).norm(),
            0.,
        );
        assert_eq!(world.contact_load(id), Some(ContactLoad::default()));
    }
}

#[test]
fn elastic_recovery_separation_and_recontact_keep_the_rut() {
    let mut world = System::default();
    let mut body = skid();
    body.fixed = true;
    body.velocity = Vec3::X;
    let id = world.add_body(body);
    let mut grid = grid();
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    let sample = |s: &System| s.scm().unwrap().node(1, 1).unwrap();
    world.step(0.01).unwrap();
    let initial = sample(&world);
    // The fixed body keeps its stored velocity of 1 m/s, which SCMTerrain reads (ChBody::GetContactPointSpeed,
    // SCMTerrain.cpp:1760): the shear displacement grows by 1 m/s times 0.01 s.
    near(initial.history.shear_displacement, 0.01);
    near(world.scm_load(id).unwrap().force.z, 18.);
    // At rest from here on, so that the shear history stays.
    world.body_mut(id).unwrap().velocity = Vec3::ZERO;
    world.body_mut(id).unwrap().position.z = 0.11;
    world.step(0.01).unwrap();
    let recovered = sample(&world);
    near(recovered.level, -0.09);
    near(recovered.stress.pressure, 100.);
    assert_eq!(recovered.history, initial.history);
    for (height, hits) in [(0.15, 9), (0.5, 0)] {
        world.body_mut(id).unwrap().position.z = height;
        world.step(0.01).unwrap();
        assert_eq!(sample(&world).body, None);
        assert_eq!(sample(&world).stress, Stress::default());
        assert_eq!(sample(&world).history, initial.history);
        assert_eq!(sample(&world).level, recovered.level);
        assert_eq!(world.scm_load(id), Some(ContactLoad::default()));
        assert_eq!(world.scm().unwrap().stats().hits, hits);
        assert_eq!(world.scm().unwrap().stats().active, 0);
    }
    world.body_mut(id).unwrap().position.z = 0.08;
    world.step(0.01).unwrap();
    near(sample(&world).history.plastic_sinkage, 0.096);
}

fn pad(margin: f64) -> Mesh {
    Mesh::new(
        vec![Vec3::new(-1., -1., 0.), Vec3::new(1., -1., 0.), Vec3::Y],
        vec![[0, 1, 2]],
        margin,
    )
    .unwrap()
}

#[test]
fn nearest_raw_surface_in_the_current_window_wins_before_margin() {
    let mut world = System::default();
    let mut grid = grid();
    for z in [-0.1, -0.1, -0.09, -0.46] {
        let mut b = Body::new(1., z * Vec3::Z).unwrap();
        b.fixed = true;
        world.add_body(b);
    }
    // Reverse insertion order. ID 0 wins the tie, ID 2's margin is
    // irrelevant and ID 3 starts below the initial 40 cm search depth.
    for id in (0..4).rev() {
        grid.add_body(id, Some(pad([0.01, 0.02, 0.08, 0.][id])), None)
            .unwrap();
    }
    assert!(world.set_scm(Some(grid)));
    world.step(0.01).unwrap();
    let cell = world.scm().unwrap().node(1, 1).unwrap();
    assert_eq!(cell.body, Some(0));
    near(cell.level, -0.11);
    // The new ray starts 40 cm below the deformed surface.
    world.step(0.01).unwrap();
    let cell = world.scm().unwrap().node(1, 1).unwrap();
    assert_eq!(cell.body, Some(3));
    near(cell.level, -0.46);
    near(world.scm_load(3).unwrap().force.z, 82.8);
    assert_eq!(world.scm_load(0), Some(ContactLoad::default()));
}

#[test]
fn spin_uses_the_previous_level_and_zero_slip_does_not_invent_a_direction() {
    let mut world = System::default();
    let mut body = skid();
    body.position.x = 0.;
    body.angular_velocity = Vec3::Y;
    let id = world.add_body(body.clone());
    let mut grid = Grid::new(Vec3::ZERO, 1, 1, 0.1, soil()).unwrap();
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    for (step, travel) in [0.001, 0.003, 0.003].into_iter().enumerate() {
        if step == 2 {
            body.angular_velocity = Vec3::ZERO;
        }
        *world.body_mut(id).unwrap() = body.clone();
        world.step(0.01).unwrap();
        let cell = world.scm().unwrap().node(0, 0).unwrap();
        near(cell.history.shear_displacement, travel);
        let load = world.scm_load(id).unwrap();
        if step == 2 {
            near(load.force.x, 0.);
        } else {
            near(load.force.x, 0.01 * cell.stress.shear);
            near(
                load.torque.y,
                if step == 0 { -0.1 } else { -0.2 } * load.force.x,
            );
        }
    }
}

#[test]
fn rejected_step_and_invalid_configuration_preserve_checkpoint_and_loads() {
    let mut world = System::default();
    let mut body = skid();
    body.velocity = Vec3::X;
    let id = world.add_body(body);
    let none = world.checkpoint().unwrap();
    let mut scene = grid();
    scene.add_body(id, None, None).unwrap();
    assert!(scene.add_body(id, None, None).is_none());
    assert!(world.set_scm(Some(scene)));
    assert!(world.set_scm(None));
    assert_eq!(world.checkpoint().unwrap(), none);
    let mut scene = grid();
    scene.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(scene)));
    world.step(0.001).unwrap();
    let load = world.scm_load(id);
    let cell = world.scm().unwrap().node(0, 0);
    let saved = world.checkpoint().unwrap();
    assert!(!world.set_scm(Some(grid())));
    let mut invalid = grid();
    invalid.add_body(id + 1, None, None).unwrap();
    assert!(!world.set_scm(Some(invalid)));
    assert_eq!(saved, world.checkpoint().unwrap());
    world.body_mut(id).unwrap().apply_force(f64::MAX * Vec3::Z);
    let pending = world.checkpoint().unwrap();
    assert_eq!(world.step(10.), Err(Error::InvalidBody));
    assert_eq!(world.checkpoint().unwrap(), pending);
    assert_eq!(world.scm_load(id), load);
    assert_eq!(world.scm().unwrap().node(0, 0), cell);
    world.body_mut(id).unwrap().clear_loads();
    assert!(System::from_checkpoint(&saved[..saved.len() - 1]).is_none());
    let mut copy = System::from_checkpoint(&saved).unwrap();
    assert_eq!(copy.scm_load(id), Some(ContactLoad::default()));
    assert_eq!(copy.scm().unwrap().stats(), Stats::default());
    for _ in 0..5 {
        copy.step(0.001).unwrap();
        world.step(0.001).unwrap();
        assert_eq!(world.checkpoint(), copy.checkpoint());
        assert_eq!(world.scm_load(id), copy.scm_load(id));
    }
}

#[test]
fn grid_rejects_unrepresentable_dimensions_and_bad_materials() {
    for (base, n, m, h) in [
        (0., 0, 1, 1.),
        (1e30, 2, 2, 1.),
        (0., usize::MAX, 2, 1.),
        (0., 1, 262145, 1.),
        (0., 2, 2, f64::MAX),
        (0., 1, 1, 0.),
        (0., 1, 1, f64::NAN),
    ] {
        assert!(Grid::new(base * Vec3::X, n, m, h, soil()).is_none());
    }
    let mut g = grid();
    let material = Material {
        cohesion: 0.,
        friction_deg: 90.,
        janosi: 1.,
        area_ratio: 1.,
    };
    assert!(g.add_body(0, None, Some(material)).is_none());
    assert!(g.node(3, 0).is_none());
    assert!(g.node(0, usize::MAX).is_none());
    let mut world = System::default();
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    g.add_body(0, None, None).unwrap();
    assert!(!world.set_scm(Some(g)));
    assert_eq!(world.scm_load(0), None);
}

#[test]
fn ray_tie_keeps_the_first_candidate_even_when_a_later_face_hits() {
    for closer in [false, true] {
        let mut system = System::default();
        let mut g = grid();
        for z in [-0.1, if closer { -0.125 } else { -0.1 }] {
            let mut body = Body::new(1., z * Vec3::Z).unwrap();
            body.fixed = true;
            system.add_body(body);
        }
        let first = Mesh::new(
            vec![
                Vec3::new(-0.5, -0.5, 0.),
                Vec3::new(0.5, -0.5, 0.),
                0.5 * Vec3::Y,
                Vec3::new(1.5, -0.5, 0.),
                Vec3::new(2.5, -0.5, 0.),
                Vec3::new(2., 0.5, 0.),
            ],
            vec![[3, 4, 5], [0, 1, 2]],
            0.01,
        )
        .unwrap();
        // The Rust and Wasm candidate order is ascending body ID, independent of registration order.
        g.add_body(1, Some(pad(0.02)), None).unwrap();
        g.add_body(0, Some(first), None).unwrap();
        assert!(system.set_scm(Some(g)));
        system.step(0.01).unwrap();
        let cell = system.scm().unwrap().node(1, 1).unwrap();
        assert_eq!(cell.body, Some(usize::from(closer)));
        near(cell.level, if closer { -0.145 } else { -0.11 });
    }
}

#[test]
fn face_radii_follow_the_winning_cpp_ray_after_restore() {
    let mut counts = [0; 2];
    for line in include_str!("scm-face-rays.csv").lines() {
        let [bits, x0, z0, r0, x1, z1, r1, margin, x, slot, expected]: [f64; 11] = line
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect::<Vec<_>>()
            .try_into()
            .unwrap();
        assert!(matches!(bits, 32. | 64.));
        counts[usize::from(bits == 64.)] += 1;
        let vertices = [(x0, z0), (x1, z1)]
            .into_iter()
            .flat_map(|(x, z)| {
                [
                    Vec3::new(x - 0.5, -0.5, z),
                    Vec3::new(x + 0.5, -0.5, z),
                    Vec3::new(x, 0.5, z),
                ]
            })
            .collect();
        let mesh = Mesh::new(vertices, vec![[0, 1, 2], [3, 4, 5]], margin)
            .unwrap()
            .with_face_radii(vec![r0, r1])
            .unwrap();
        assert_eq!(mesh.face_radii(), Some([r0, r1].as_slice()));
        let mut system = System::default();
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.fixed = true;
        system.add_body(body);
        let mut grid = Grid::new(x * Vec3::X, 1, 1, 0.1, soil()).unwrap();
        grid.add_body(0, Some(mesh), None).unwrap();
        assert!(system.set_scm(Some(grid)));
        let saved = system.checkpoint().unwrap();
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(saved, restored.checkpoint().unwrap());
        for world in [&mut system, &mut restored] {
            world.step(0.01).unwrap();
            let cell = world.scm().unwrap().node(0, 0).unwrap();
            assert_eq!(cell.body, (slot == 0.).then_some(0));
            let tolerance = if bits == 32. { 2e-9 } else { 1e-14 };
            assert!(
                (cell.level - expected).abs() < tolerance,
                "{line} gave {}",
                cell.level
            );
        }
    }
    assert_eq!(counts, [12, 12]);
}

#[test]
fn face_radii_require_a_plain_mesh_and_one_finite_sum_per_face() {
    for radii in [
        vec![],
        vec![0., 0.],
        vec![-1.],
        vec![f64::NAN],
        vec![f64::INFINITY],
    ] {
        assert!(pad(0.01).with_face_radii(radii).is_none());
    }
    assert!(pad(f64::MAX).with_face_radii(vec![f64::MAX]).is_none());
    let flat = pad(0.);
    let rounded = Mesh::rounded(
        flat.vertices().to_vec(),
        flat.triangles().to_vec(),
        0.01,
        0.,
    )
    .unwrap();
    assert!(rounded.with_face_radii(vec![0.]).is_none());
}
