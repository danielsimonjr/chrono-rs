//! Explicit projection of a bar tip against fixed and moving planes.
//! The stationary reference trajectories come from fea-plane.sh with and without --rebound.
use chrono_rs::{
    fea::{Error, ExplicitMethod, Mesh, NodePlane, PlaneContact, Projection},
    math::Vec3,
    solver::ChronoPsor,
};

const DT: f64 = 1. / 128.;
const HEIGHT: f64 = 1. / 8.;
const METHOD: ExplicitMethod = ExplicitMethod::SemiImplicit;

fn settings() -> Projection {
    Projection {
        stabilization: 0.75,
        max_recovery_speed: 1. / 256.,
        solver: ChronoPsor {
            max_iterations: 4,
            ..ChronoPsor::default()
        },
    }
}

fn plane(friction: f64) -> NodePlane {
    NodePlane {
        node: 1,
        normal: Vec3::Z,
        offset: HEIGHT,
        friction,
    }
}

fn bar() -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    mesh.add_node(Vec3::Z * (1. + HEIGHT), true).unwrap();
    mesh.add_node(Vec3::Z * HEIGHT, false).unwrap();
    mesh.add_bar(0, 1, 0.25, 16., 400., 1. / 64.).unwrap();
    mesh
}

#[test]
fn sliding_sticking_and_release_match_chrono() {
    replay_chrono(
        include_str!("fea-plane.csv"),
        0.,
        [(61, 60), (7, 7), (65, 64)],
    );
}

#[test]
fn rebound_with_friction_matches_chrono() {
    replay_chrono(
        include_str!("fea-rebound.csv"),
        0.5,
        [(22, 20), (6, 6), (22, 22)],
    );
}

fn replay_chrono(csv: &str, restitution: f64, counts: [(usize, usize); 3]) {
    let mut rows = csv.lines();
    for (friction, expected) in [0., 0.5, 2.].into_iter().zip(counts) {
        let mut mesh = bar();
        let surface = PlaneContact {
            restitution,
            bounce_threshold: 1. / 256.,
            ..plane(friction).into()
        };
        let (mut contacts, mut loaded) = (0, 0);
        mesh.set_load(1, Vec3::new(3., 4., -4.)).unwrap();
        for step in 1..=128 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 13);
            assert_eq!(row[..3], [friction, step as f64, step as f64 * DT]);
            if step == 65 {
                mesh.set_load(1, Vec3::Z * 8.).unwrap();
            }
            let touching = mesh.node(1).unwrap().position.z <= HEIGHT;
            assert_eq!(row[9], f64::from(touching));
            let mut free = mesh.clone();
            free.step_with(DT, METHOD).unwrap();
            let reactions = if restitution == 0. {
                mesh.step_projected_contacts(DT, METHOD, &[], &[surface.plane], settings())
            } else {
                mesh.step_projected_surfaces(DT, METHOD, &[], &[surface], settings())
            }
            .unwrap();
            assert_eq!(reactions.len(), 1);
            assert_eq!(mesh.time(), row[2]);
            let tip = mesh.node(1).unwrap();
            let force = reactions[0];
            contacts += usize::from(touching);
            loaded += usize::from(force != Vec3::ZERO);
            for (column, value) in [(3, tip.position), (6, tip.velocity), (10, force)] {
                for (i, component) in [value.x, value.y, value.z].into_iter().enumerate() {
                    let expected = row[column + i];
                    assert!(
                        (component - expected).abs() < 1e-12,
                        "friction {friction}, step {step}, field {}, {component} vs {expected}",
                        column + i
                    );
                }
            }
            assert!(force.z >= 0.);
            assert!(force.x.hypot(force.y) <= friction * force.z + 1e-13);
            if !touching {
                assert_eq!(force, Vec3::ZERO);
            }
            let predicted = free.node(1).unwrap();
            let dv = tip.velocity - predicted.velocity;
            assert!((dv * tip.mass - force * DT).norm() < 1e-13);
            assert!((tip.position - predicted.position - dv * DT).norm() < 1e-13);
            assert_eq!(tip.load, predicted.load);
            assert_eq!(mesh.node(0).unwrap().position, Vec3::Z * (HEIGHT + 1.));
        }
        assert_eq!((contacts, loaded), expected);
    }
    assert!(rows.next().is_none());
}

#[test]
fn belt_motion_drives_tangential_slip_and_sticking() {
    // The belt speed corresponds to 3 N and 4 N on the two tangential axes.
    let velocity = Vec3::new(3., 4., 0.) * (DT / 2.);
    for (mu, expected) in [
        (0., Vec3::Z * 4.),
        (0.5, Vec3::new(1.56, 2.08, 5.2)),
        (2., Vec3::new(3., 4., 4.)),
    ] {
        let mut mesh = bar();
        mesh.set_load(1, -Vec3::Z * 4.).unwrap();
        let belt = PlaneContact {
            velocity,
            ..plane(mu).into()
        };
        let force = mesh
            .step_projected_surfaces(DT, METHOD, &[], &[belt], settings())
            .unwrap()[0];
        assert!((force - expected).norm() < 1e-13);
        let tip = mesh.node(1).unwrap();
        assert!((tip.velocity - (expected + tip.load) * (DT / tip.mass)).norm() < 1e-14);
        if mu == 2. {
            assert_eq!(tip.velocity, velocity);
        }
    }
}

#[test]
fn rising_plane_uses_supplied_offset_and_strict_predicted_rebound_threshold() {
    let mut mesh = bar();
    let mut lift = PlaneContact {
        plane: NodePlane {
            offset: HEIGHT - DT * DT,
            ..plane(0.)
        },
        velocity: Vec3::Z * DT,
        restitution: 0.5,
        bounce_threshold: DT,
    };
    let step = |m: &mut Mesh, surface| {
        m.step_projected_surfaces(DT, METHOD, &[], &[surface], settings())
            .unwrap()[0]
    };
    assert_eq!(step(&mut mesh, lift), Vec3::ZERO);
    lift.plane.offset += lift.velocity.z * DT;
    mesh.set_load(1, -Vec3::Z * 2.).unwrap();
    // The free velocity is -DT and the lift rises at DT. The predicted
    // relative rebound is DT, so equality settles at the lift's speed.
    let mut settling = mesh.clone();
    assert_eq!(step(&mut settling, lift), Vec3::Z * 4.);
    assert_eq!(settling.node(1).unwrap().velocity, lift.velocity);
    lift.bounce_threshold = DT / 2.;
    assert_eq!(step(&mut mesh, lift), Vec3::Z * 6.);
    assert_eq!(mesh.node(1).unwrap().velocity, lift.velocity * 2.);
}

#[test]
fn first_crossing_is_unconstrained_then_recovery_uses_the_incoming_gap() {
    let mut mesh = bar();
    mesh.set_load(1, Vec3::Z * -4.).unwrap();
    let wall = NodePlane {
        normal: Vec3::Z * 7.,
        offset: HEIGHT - DT * DT,
        ..plane(0.)
    };
    let step = |mesh: &mut Mesh| {
        mesh.step_projected_contacts(DT, METHOD, &[], &[wall], settings())
            .unwrap()[0]
    };
    assert_eq!(step(&mut mesh), Vec3::ZERO);
    // At 2 m/s² the tip crossed halfway through the first displacement.
    assert_eq!(mesh.node(1).unwrap().position.z, HEIGHT - 2. * DT * DT);
    let mut uncapped = mesh.clone();
    let options = Projection {
        max_recovery_speed: 1.,
        ..settings()
    };
    uncapped
        .step_projected_contacts(DT, METHOD, &[], &[wall], options)
        .unwrap();
    assert_eq!(
        uncapped.node(1).unwrap().velocity.z,
        options.stabilization * DT
    );
    assert!(step(&mut mesh).z > 0.);
    assert_eq!(
        mesh.node(1).unwrap().velocity.z,
        settings().max_recovery_speed
    );
}

#[test]
fn oblique_normal_and_slip_are_projected_in_world_coordinates() {
    let mut mesh = bar();
    let wall = NodePlane {
        normal: Vec3::new(-3., 4., 0.),
        offset: 0.,
        ..plane(0.5)
    };
    let n = Vec3::new(-0.6, 0.8, 0.);
    mesh.set_load(1, -n * 4. + Vec3::Z * 3.).unwrap();
    let reaction = mesh
        .step_projected_contacts(DT, METHOD, &[], &[wall], settings())
        .unwrap()[0];
    // Projection of (4, -3) onto the friction cone has normal
    // (4 + 0.5 * 3) / (1 + 0.5²) and tangential component -2.2.
    assert!((reaction - (n * 4.4 - Vec3::Z * 2.2)).norm() < 1e-13);
}

#[test]
fn one_sweep_projects_links_before_planes_and_keeps_inactive_slots() {
    let mut mesh = bar();
    mesh.add_node(Vec3::Z * HEIGHT, false).unwrap();
    mesh.add_bar(0, 2, 0.25, 16., 400., 1. / 64.).unwrap();
    mesh.set_load(1, Vec3::Z * -4.).unwrap();
    let mut options = settings();
    options.solver.max_iterations = 1;
    let inactive = NodePlane {
        node: 2,
        offset: 0.,
        ..plane(0.)
    };
    let walls = [
        inactive,
        plane(0.),
        NodePlane {
            normal: Vec3::X,
            offset: -1.,
            ..inactive
        },
    ];
    let reactions = mesh
        .step_projected_contacts(0.125, ExplicitMethod::Euler, &[[2, 1]], &walls, options)
        .unwrap();
    // Free speeds (-1/4, 0) become (-1/8, -1/8) after the link impulse.
    // Only the first tip is then stopped by the active plane.
    assert_eq!(
        reactions,
        [-Vec3::Z * 2., Vec3::ZERO, Vec3::Z * 2., Vec3::ZERO]
    );
    assert_eq!(mesh.node(1).unwrap().velocity, Vec3::ZERO);
    assert_eq!(mesh.node(2).unwrap().velocity, -Vec3::Z * 0.125);
}

fn unchanged(mesh: &Mesh, before: &Mesh) {
    assert_eq!(mesh.time(), before.time());
    for id in [0, 1] {
        let a = mesh.node(id).unwrap();
        let b = before.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
    }
}

#[test]
fn invalid_surface_data_is_rejected_even_for_separated_planes() {
    let mut mesh = bar();
    mesh.set_load(1, -Vec3::Z * 2.).unwrap();
    let before = mesh.clone();
    let gap: PlaneContact = NodePlane {
        offset: 0.,
        ..plane(0.)
    }
    .into();
    let mut reject = |bad| {
        assert_eq!(
            mesh.step_projected_surfaces(DT, METHOD, &[], &[plane(0.).into(), bad], settings()),
            Err(Error::InvalidProjection)
        );
        unchanged(&mesh, &before);
    };
    for velocity in [
        Vec3::new(0., f64::NAN, 0.),
        Vec3::new(0., 0., f64::INFINITY),
    ] {
        reject(PlaneContact { velocity, ..gap });
    }
    for restitution in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
        reject(PlaneContact { restitution, ..gap });
    }
    for bounce_threshold in [-0.1, f64::NAN, f64::INFINITY] {
        reject(PlaneContact {
            bounce_threshold,
            ..gap
        });
    }
}

#[test]
fn invalid_planes_and_post_projection_collapse_leave_the_bar_unchanged() {
    let mut mesh = bar();
    let before = mesh.clone();
    let good = plane(0.5);
    let mut reject = |bad, error| {
        assert_eq!(
            mesh.step_projected_contacts(DT, METHOD, &[], &[good, bad], settings()),
            Err(error)
        );
        unchanged(&mesh, &before);
    };
    reject(NodePlane { node: 2, ..good }, Error::InvalidNode);
    reject(NodePlane { node: 0, ..good }, Error::InvalidProjection);
    for normal in [
        Vec3::ZERO,
        Vec3::new(f64::NAN, 0., 0.),
        Vec3::new(0., f64::INFINITY, 0.),
    ] {
        reject(NodePlane { normal, ..good }, Error::InvalidProjection);
    }
    for offset in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        reject(NodePlane { offset, ..good }, Error::InvalidProjection);
    }
    for friction in [-1., f64::NAN, f64::INFINITY] {
        reject(NodePlane { friction, ..good }, Error::InvalidProjection);
    }
    let options = Projection {
        stabilization: 1.,
        max_recovery_speed: 2.,
        ..settings()
    };
    let wall = NodePlane {
        offset: HEIGHT + 1.,
        ..plane(0.)
    };
    assert_eq!(
        mesh.step_projected_contacts(1., METHOD, &[], &[wall], options),
        Err(Error::DegenerateBar)
    );
    unchanged(&mesh, &before);
}
