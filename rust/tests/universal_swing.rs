//! Two freely moving supports with compatible initial anchor velocities.
use chrono_rs::{
    joints::{Joint, Solver},
    math::Vec3,
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 1024.;
const ARMS: [Vec3; 2] = [
    Vec3::new(0.125, 0.0625, 0.5),
    Vec3::new(-0.0625, 0.125, -0.75),
];

fn fixture() -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 50,
        tolerance: 0.,
        ..Default::default()
    }));
    let point = Vec3::new(0.5, -0.25, 1.);
    let drift = Vec3::new(0.125, 0.25, -0.0625);
    for (i, (mass, inertia, omega)) in [
        (2., Vec3::new(0.5, 0.625, 0.375), Vec3::X * 1.5),
        (1., Vec3::new(0.375, 0.25, 0.3125), Vec3::Y * (-1.25)),
    ]
    .into_iter()
    .enumerate()
    {
        let mut body = Body::new(mass, point + ARMS[i]).unwrap();
        body.inertia = inertia;
        body.velocity = drift + omega.cross(ARMS[i]);
        body.angular_velocity = omega;
        world.add_body(body);
    }
    world
        .joints
        .push(Joint::universal(0, 1, point, Vec3::X, Vec3::Y, world.bodies()).unwrap());
    world
}

fn step(world: &mut System) {
    world.body_mut(0).unwrap().apply_force(8. * Vec3::Z);
    world.body_mut(1).unwrap().apply_force(-8. * Vec3::Z);
    world.step(DT).unwrap();
}

#[test]
fn swing_and_both_reaction_wrenches_match_chrono() {
    let mut rows = include_str!("universal-swing.csv").lines();
    let mut world = fixture();
    assert!(world.universal_reactions(0).is_none());
    let mut restored = None;
    let mut max_shift: f64 = 0.;
    for n in 1..=4096 {
        let incoming = [0, 1].map(|i| world.body(i).unwrap().velocity);
        step(&mut world);
        let loads = world.universal_reactions(0).unwrap();
        let [a, b] = loads;
        let legacy = world.universal_reaction(0).unwrap();
        assert_eq!(legacy.force, a.force);
        assert_eq!(legacy.torque, -b.torque);
        assert_eq!(a.force, -b.force);
        max_shift = max_shift.max((a.torque + b.torque).norm());
        let drift = b.anchor - a.anchor;
        let net_moment = a.center_torque + b.center_torque + (a.center - b.center).cross(a.force);
        assert!(net_moment.norm() < 1e-12);
        let first = world.body(0).unwrap().orientation;
        let second = world.body(1).unwrap().orientation;
        let dot = first.rotate(Vec3::X).dot(second.rotate(Vec3::Y));
        assert!(drift.norm() < 2e-6 && dot.abs() < 2e-6);
        let mut values = vec![f64::from(n), world.time()];
        for (i, load) in loads.iter().enumerate() {
            let body = world.body(i).unwrap();
            let q = body.orientation;
            assert_eq!(load.center, body.position);
            assert!((load.anchor - body.point_to_world(-ARMS[i])).norm() < 1e-13);
            let external = Vec3::Z * [8., -8.][i];
            let total = body.mass() * (body.velocity - incoming[i]) / DT;
            assert!((total - external - load.force).norm() < 1e-10);
            let p = body.position;
            values.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            for v in [
                body.velocity,
                body.angular_velocity,
                load.anchor,
                load.force,
                load.torque,
                load.center_torque,
            ] {
                values.extend([v.x, v.y, v.z]);
            }
        }
        if n == 2048 {
            let replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
            assert!(replay.universal_reactions(0).is_none());
            restored = Some(replay);
        } else if let Some(replay) = &mut restored {
            step(replay);
            assert_eq!(replay.universal_reactions(0), Some(loads));
        }
        if n != 1 && n % 64 != 0 {
            continue;
        }
        let q = first.conjugate() * second;
        values.extend([q.w, q.x, q.y, q.z, drift.x, drift.y, drift.z, dot]);
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), values.len());
        for (i, (actual, expected)) in values.into_iter().zip(row).enumerate() {
            let tol = match i {
                0..=1 => 0.,
                18..=20 | 43..=45 => 3e-9,
                21..=26 | 46..=51 => 1e-9,
                56..=59 => 1e-12,
                _ => 1e-10,
            };
            assert!(
                (actual - expected).abs() <= tol,
                "step={n}, field={i}: {actual} vs {expected}"
            );
        }
    }
    assert!(rows.next().is_none());
    assert!(max_shift > 2e-6);
    assert!(world.universal_reactions(1).is_none());
    let last = world.universal_reactions(0);
    world.body_mut(0).unwrap().position = Vec3::ZERO;
    assert_eq!(last, world.universal_reactions(0));
    assert!(world.step(-DT).is_err());
    assert_eq!(last, world.universal_reactions(0));
}
