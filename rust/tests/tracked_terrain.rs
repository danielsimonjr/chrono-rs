//! [TrackedDrive] on the ground against the wrapper marder::Marder on a RigidTerrain, stepped by
//! ChTrackedVehicle::Synchronize and Advance (src/tests/rust/tracked-terrain.sh): the solver of ChVehicle and the
//! contacts of the shoes with the ground, the sprockets, the wheels, the rollers and each other, which the table gives.
//!
//! Case 0 takes the step after Initialize, with the shoes some millimetres in the ground. Case 1 restarts from the
//! compiled states 400 and 600 of the moving vehicle: six calls of Synchronize with the recorded axle speeds give the
//! powertrain its state, as its torque comes from the speeds of the steps before.
//!
//! ChSolverBB stops at 150 iterations far from convergence, so a step amplifies rounding. The tolerances were declared
//! before the comparison as ten times what a move of the chassis by seven units in the last place changes in the compiled
//! steps (`MOVE=7`): [SENSITIVITY].
use chrono_rs::{
    coupled::Couplings,
    driveline::track::VEHICLE_BB_ITERATIONS,
    geometry::Contact,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, Body, Hit, Material, Nsc, System},
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    vehicle_models::{
        tracked_model::TrackedModel,
        tracked_sync::TrackedDrive,
        wrapper::{EngineKind, TransmissionKind},
    },
};

const DT: f64 = 5e-4;
/// Case, state after the step, and the largest changes of the compiled positions (m), velocities (m/s), angular
/// velocities (rad/s) and queries (relative above 1) for `MOVE=7`.
const SENSITIVITY: [(usize, usize, [f64; 4]); 4] = [
    (0, 1, [3.9e-12, 7.8e-9, 1.1e-7, 4.0e-9]),
    (1, 401, [7.4e-13, 1.5e-9, 1.2e-8, 1.6e-9]),
    (1, 601, [7.8e-12, 1.6e-8, 1.6e-7, 1.4e-9]),
    (1, 602, [4.9e-9, 9.7e-6, 7.4e-5, 5.5e-7]),
];

fn rows(kind: f64, case: usize, step: usize) -> Vec<Vec<f64>> {
    include_str!("tracked-terrain.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|s| s.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind && r[1] == case as f64 && r[2] == step as f64)
        .collect()
}

struct Run {
    world: System,
    train: Train,
    links: Couplings,
    car: TrackedDrive,
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn build(case: usize) -> Run {
    let mut m = TrackedModel::new("Marder").unwrap();
    m.set_compiled_quirks(true);
    m.set_engine_type(EngineKind::SimpleMap);
    m.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    let height = rows(4., case, 0)[0][3];
    assert!(m.set_init_position(Frame::new(height * Vec3::Z, Quat::IDENTITY)));
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.set_nsc(Some(Nsc {
        recovery: 1.,
        bounce_threshold: 0.15,
        ..Nsc::default()
    }));
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: VEHICLE_BB_ITERATIONS,
        record_violation: false,
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let car = TrackedDrive::install(&m, &mut world, &mut train, &mut links).unwrap();
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    ground.material = Material {
        friction: Some(f64::from(0.9f32)),
        restitution: Some(f64::from(0.01f32)),
        ..Material::default()
    };
    world.add_body(ground);
    Run {
        world,
        train,
        links,
        car,
    }
}

/// The largest errors of the bodies in state `n`: position (m), velocity (m/s) and angular velocity (rad/s).
fn bodies(run: &Run, case: usize, n: usize) -> [f64; 3] {
    let all = rows(1., case, n);
    assert_eq!(all.len(), run.world.bodies().len());
    let mut worst = [0f64; 3];
    for r in &all {
        let b = run.world.body(r[3] as usize).unwrap();
        let q = Quat::new(r[7], r[8], r[9], r[10]);
        let turn = (b.orientation.conjugate() * q).vector().norm();
        let errors = [
            (b.position - v3(&r[4..])).norm().max(turn),
            (b.velocity - v3(&r[11..])).norm(),
            (b.angular_velocity - v3(&r[14..])).norm(),
        ];
        for (w, e) in worst.iter_mut().zip(errors) {
            *w = w.max(e);
        }
    }
    worst
}

/// The axle speeds, the sprocket torques, the driveshaft speed, the powertrain torque, the engine speed and the gear.
fn queries(run: &Run) -> Vec<f64> {
    let (car, train) = (&run.car, &run.train);
    let mut v = car.axles.map(|a| train.shafts[a].speed).to_vec();
    v.extend(car.sprocket_torques(train).unwrap());
    let q = car.powertrain_queries(train, &run.links).unwrap();
    v.extend([
        car.driveshaft_speed(train).unwrap(),
        car.powertrain_torque(train).unwrap(),
        q.motor_speed,
        f64::from(q.gear),
    ]);
    v
}

impl Run {
    fn synchronize(&mut self, case: usize, n: usize) {
        let r = &rows(0., case, n)[0];
        let mut d = DriverCommands::default();
        assert!(d.set_throttle(r[3]) && d.set_steering(r[4]) && d.set_braking(r[5]));
        self.car
            .synchronize(&mut self.world, &mut self.train, &d)
            .unwrap();
    }

    /// Give the bodies and the shafts the compiled state `n`, as the six steps before it left the powertrain.
    fn restart(&mut self, case: usize, n: usize) {
        for k in n - 6..=n {
            let r = &rows(0., case, k)[0];
            for (side, &axle) in self.car.axles.iter().enumerate() {
                self.train.shafts[axle].speed = r[6 + side];
            }
            if k < n {
                self.synchronize(case, k);
            }
        }
        let r = &rows(5., case, n)[0];
        assert_eq!((r.len(), self.train.shafts.len()), (7, 4));
        for (shaft, speed) in self.train.shafts.iter_mut().zip([r[3], r[5], r[4], r[6]]) {
            shaft.speed = speed;
        }
        for r in rows(1., case, n) {
            let b = self.world.body_mut(r[3] as usize).unwrap();
            b.position = v3(&r[4..]);
            b.orientation = Quat::new(r[7], r[8], r[9], r[10]);
            b.velocity = v3(&r[11..]);
            b.angular_velocity = v3(&r[14..]);
        }
    }

    fn step(&mut self, case: usize, n: usize) -> Vec<Hit> {
        let hits: Vec<Hit> = rows(2., case, n)
            .iter()
            .map(|r| Hit {
                a: r[3] as usize,
                b: r[4] as usize,
                contact: Contact {
                    point_a: v3(&r[5..]),
                    point_b: v3(&r[8..]),
                    normal: v3(&r[11..]),
                    depth: r[14],
                    effective_radius: r[15],
                },
            })
            .collect();
        self.synchronize(case, n);
        assert!(self.world.set_custom_contacts(&hits));
        self.car
            .advance(&mut self.world, &mut self.train, &mut self.links, DT)
            .unwrap();
        hits
    }
}

fn replay(case: usize, start: usize, steps: usize, contacts: [usize; 2]) {
    let mut run = build(case);
    if start > 0 {
        run.restart(case, start);
    }
    let state = bodies(&run, case, start);
    assert!(state.iter().all(|e| *e <= 1e-12), "{state:?}");
    let ground = run.world.bodies().len() - 1;
    let gears = run.car.installed.tracks.each_ref().map(|t| t.sprocket);
    for k in 0..steps {
        let hits = run.step(case, start + k);
        // The table must hold the contacts that the case is about.
        let with = |f: &dyn Fn(usize) -> bool| hits.iter().filter(|h| f(h.a) || f(h.b)).count();
        let found = [with(&|b| b == ground), with(&|b| gears.contains(&b))];
        assert!(
            found[0] >= contacts[0] && found[1] >= contacts[1],
            "{found:?}"
        );
        let errors = bodies(&run, case, start + k + 1);
        let r = &rows(3., case, start + k + 1)[0][3..];
        let own = queries(&run);
        assert_eq!(own.len(), r.len());
        let query = own
            .iter()
            .zip(r)
            .fold(0f64, |m, (a, b)| m.max((a - b).abs() / b.abs().max(1.)));
        eprintln!(
            "case {case} step {}: {} contacts, {} with the ground, {} with the sprockets: {errors:?}, queries {query:e}",
            start + k,
            hits.len(),
            found[0],
            found[1],
        );
        let after = start + k + 1;
        let (.., limit) = SENSITIVITY
            .iter()
            .find(|s| (s.0, s.1) == (case, after))
            .unwrap();
        for (e, limit) in errors.iter().chain([&query]).zip(limit) {
            assert!(
                *e <= 10. * limit,
                "case {case} state {after}: {errors:?} {query:e}, {limit:e}"
            );
        }
    }
}

#[test]
fn marder_lands_on_the_ground() {
    replay(0, 0, 1, [1, 1]);
}

#[test]
fn marder_drives_from_a_compiled_state() {
    replay(1, 400, 1, [1, 1]);
    replay(1, 600, 2, [1, 1]);
}
