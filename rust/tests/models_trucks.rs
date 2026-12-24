//! The truck vehicle classes against the compiled C++ (src/tests/rust/models-trucks.sh):
//! the roll stabilizer of Duro_Vehicle::Initialize (models-trucks-stabilizer.csv) and the
//! spring and shock queries of Duro_Vehicle and U401_Vehicle after Initialize
//! (models-trucks-springs.csv).
use chrono_rs::{
    coupled::Couplings,
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    vehicle_models::{
        self,
        trucks::{self, RollStabilizer},
    },
    wheeled::{ShaftVehicle, ShaftVehicleSpec},
};
use std::collections::BTreeMap;

// Positions are sums of the chassis frame and the hardpoints [m]; rotations and
// axes one quaternion product [-]; masses and inertias are copied [kg, kg.m2].
const POSITION: f64 = 1e-12;
const VALUE: f64 = 1e-15;
// Spring and shock lengths are distances of installed hardpoints [m] and speeds in m/s; the forces
// [N] are about 1e4 N from a stiffness or a curve: 1e-9 N, a few ulps of the force.
const LENGTH: f64 = 1e-12;
const FORCE: f64 = 1e-9;

fn table(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn spec(name: &str) -> ShaftVehicleSpec {
    let list: Vec<(&str, String)> = vehicle_models::classes()
        .into_iter()
        .map(|(_, c)| (c, vehicle_models::json(c).unwrap()))
        .collect();
    let parts: BTreeMap<&str, &str> = list.iter().map(|(k, v)| (*k, v.as_str())).collect();
    ShaftVehicleSpec::from_json(&vehicle_models::json(name).unwrap(), &parts).unwrap()
}

struct Scene {
    world: System,
    train: Train,
    links: Couplings,
}

fn scene() -> Scene {
    Scene {
        world: System::new(Vec3::ZERO),
        train: Train::default(),
        links: Couplings::default(),
    }
}

fn duro(s: &mut Scene, frame: Frame) -> (ShaftVehicle, RollStabilizer) {
    trucks::install_duro(
        &spec("Duro_Vehicle"),
        (&mut s.world, &mut s.train, &mut s.links),
        frame,
        0.,
        [0.; 4],
    )
    .unwrap()
}

fn turned() -> Frame {
    Frame::new(Vec3::new(1., 2., 0.5), Quat::from_axis_angle(Vec3::Z, 0.3))
}

#[test]
fn duro_roll_stabilizer_matches_cpp() {
    let rows = table(include_str!("models-trucks-stabilizer.csv"));
    let mut s = scene();
    let before = s.world.bodies().len();
    let (car, st) = duro(&mut s, turned());
    let bodies = st.bodies();
    // The compiled Duro has 24 bodies after Initialize (models-trucks-configs.csv), 6 of them the stabilizer.
    assert_eq!(s.world.bodies().len() - before, 24);
    let mut worst = 0f64;
    let mut seen = [0; 2];
    for r in &rows {
        let k = r[1] as usize;
        if r[0] == 0. {
            seen[0] += 1;
            let b = s.world.body(bodies[k]).unwrap();
            assert_eq!(b.mass(), r[2]);
            let e = (b.position - Vec3::new(r[3], r[4], r[5])).norm();
            assert!(e <= POSITION, "body {k} {e:e}");
            let q = b.orientation;
            let eq = [q.w - r[6], q.x - r[7], q.y - r[8], q.z - r[9]]
                .iter()
                .fold(0f64, |m, d| m.max(d.abs()));
            assert!(eq <= VALUE, "body {k} rotation {eq:e}");
            assert_eq!(b.inertia, Vec3::new(r[10], r[11], r[12]));
            worst = worst.max(e).max(eq);
        } else {
            seen[1] += 1;
            let id = st.joints()[k];
            let joint = s.world.joints.get(id).unwrap();
            let Joint::Anchored {
                b,
                local_b,
                rotation,
                ..
            } = *joint
            else {
                panic!("joint {k}");
            };
            let body = s.world.body(b).unwrap();
            let point = body.position + body.orientation.rotate(local_b);
            let e = (point - Vec3::new(r[3], r[4], r[5])).norm();
            assert!(e <= POSITION, "joint {k} {e:e}");
            worst = worst.max(e);
            // The bodies: 0 chassis, 4 front tube, 14 rear tube, 18.. stabilizer bodies in the C++ system.
            let map = |c: f64| match c as usize {
                0 => car.chassis.body,
                4 => {
                    trucks::dedion_connectors(
                        &spec("Duro_Vehicle").axles[0],
                        &car.front,
                        Frame::IDENTITY,
                    )
                    .unwrap()
                    .1
                }
                14 => {
                    trucks::dedion_connectors(
                        &spec("Duro_Vehicle").axles[1],
                        &car.rear,
                        Frame::IDENTITY,
                    )
                    .unwrap()
                    .1
                }
                i => bodies[i - 18],
            };
            assert_eq!(joint.bodies(), [map(r[9]), map(r[10])], "joint {k}");
            match (r[2], rotation) {
                (0., Rotation::Hinge { axis_b, .. }) => {
                    let axis = body.orientation.rotate(axis_b);
                    let e = (axis - Vec3::new(r[6], r[7], r[8])).norm();
                    assert!(e <= VALUE * 10., "joint {k} axis {e:e}");
                    worst = worst.max(e);
                }
                (1., Rotation::Free) => {}
                _ => panic!("joint {k} kind"),
            }
        }
    }
    assert_eq!(seen, [6, 10]);
    println!("roll stabilizer: 6 bodies, 10 joints, largest error {worst:.2e}");
}

#[test]
fn duro_and_u401_spring_and_shock_queries_match_cpp() {
    let rows = table(include_str!("models-trucks-springs.csv"));
    assert_eq!(rows.len(), 8);
    let mut worst = 0f64;
    for variant in 0..2 {
        let mut s = scene();
        let origin = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
        let car = if variant == 0 {
            duro(&mut s, origin).0
        } else {
            spec("U401_Vehicle")
                .install(
                    &mut s.world,
                    &mut s.train,
                    &mut s.links,
                    origin,
                    0.,
                    [0.; 4],
                )
                .unwrap()
        };
        let axles = [&car.front, &car.rear];
        for r in rows.iter().filter(|r| r[0] == variant as f64) {
            let (axle, side) = (r[1] as usize, r[2] as usize);
            let spring = trucks::spring_query(&axles, &s.world, axle, side).unwrap();
            let shock = trucks::shock_query(&axles, &s.world, axle, side).unwrap();
            let port = [
                spring.length,
                spring.deformation,
                spring.force,
                shock.length,
                shock.velocity,
                shock.force,
            ];
            for (k, (a, b)) in port.iter().zip(&r[3..]).enumerate() {
                let e = (a - b).abs();
                let bound = if k == 2 || k == 5 { FORCE } else { LENGTH };
                assert!(
                    e <= bound,
                    "variant {variant} axle {axle} side {side} column {k}: {a} against {b}"
                );
                worst = worst.max(e);
            }
        }
        assert!(trucks::spring_query(&axles, &s.world, 2, 0).is_none());
        assert!(trucks::shock_query(&axles, &s.world, 0, 2).is_none());
    }
    println!("spring and shock queries: 8 rows, largest error {worst:.2e}");
}

#[test]
fn the_stabilizer_is_refused_without_de_dion_axles_and_leaves_the_scene_unchanged() {
    let mut s = scene();
    let origin = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
    // U401_Vehicle has push pipe axles: no connector points.
    let snapshot = |s: &Scene| format!("{:?} {:?} {:?}", s.world, s.train, s.links);
    let before = snapshot(&s);
    assert!(trucks::install_duro(
        &spec("U401_Vehicle"),
        (&mut s.world, &mut s.train, &mut s.links),
        origin,
        0.,
        [0.; 4],
    )
    .is_none());
    assert_eq!(snapshot(&s), before);
    // A chassis ID or a point that does not fit.
    let (car, _) = duro(&mut s, origin);
    let world = snapshot(&s);
    let p = ([Vec3::ZERO; 2], car.chassis.body);
    let bad = ([Vec3::new(f64::NAN, 0., 0.); 2], car.chassis.body);
    assert!(RollStabilizer::install(&mut s.world, usize::MAX, origin, p, p).is_none());
    assert!(RollStabilizer::install(&mut s.world, car.chassis.body, origin, bad, p).is_none());
    assert!(
        RollStabilizer::install(&mut s.world, car.chassis.body, origin, p, (p.0, usize::MAX))
            .is_none()
    );
    assert_eq!(snapshot(&s), world);
}
