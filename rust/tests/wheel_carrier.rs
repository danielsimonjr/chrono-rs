//! ChVehicleCosimDBPRigImposedSlip and ChFialaTire with a dynamic carrier.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    terrain::Terrain,
    wheel::{CarrierRig, FialaTire, RigParticipant::*, SlipActuation, SlipRig},
};
const TIRE: &str = include_str!("../../data/vehicle/generic/tire/FialaTire.json");
const DT: f64 = 1. / 128.;

#[test]
fn carrier_matches_chrono_and_waits_for_all_participants() {
    let mut road = Terrain::flat(-0.02, 0.8).unwrap();
    for (center, length, mu) in [
        (Vec3::new(-0.5, 0., 0.), 1., 0.08),
        (Vec3::new(0.125, 0., 1. / 256.), 0.25, 0.8),
    ] {
        road.add_patch(Frame::new(center, Quat::IDENTITY), length, 2., mu)
            .unwrap();
    }
    let mut rows = include_str!("wheel-carrier.csv").lines();
    for (scenario, (command, slip)) in [
        (SlipActuation::Linear(2.5), 0.25),
        (SlipActuation::Angular(8.), -0.25),
    ]
    .into_iter()
    .enumerate()
    {
        let tire = FialaTire::from_json(TIRE).unwrap();
        let center = Vec3::new(-0.125, 0., 0.3099 - 0.01);
        let profile = SlipRig::new(tire, center, command, slip, 0., 1. / 16.).unwrap();
        assert!(CarrierRig::new(profile.clone(), 0., 0.1, -9.81).is_none());
        let mut rig = CarrierRig::new(profile, 300., 0.1, -9.81).unwrap();
        let mut impulse = Vec3::ZERO;
        let mut tire_work = 0.;
        let mut unloaded = vec![];
        for step in 0..48 {
            assert!(rig.advance(Chassis, DT).is_none());
            assert!(rig.synchronize(&road, 0.).is_none());
            let sample = rig.synchronize(&road, DT).unwrap();
            if sample.force.z == 0. {
                unloaded.push(step);
            }
            assert!((sample.power - sample.patch_power).abs() < 1e-9);
            impulse -= sample.force * DT;
            tire_work += sample.power * DT;
            for sub in 0..2 {
                for _ in 0..2 {
                    rig.advance(Tire, DT / 4.).unwrap();
                }
                let s = rig.advance(Chassis, DT / 2.).unwrap();
                let actual = [
                    scenario as f64,
                    step as f64,
                    sub as f64,
                    s.spindle.time,
                    sample.force.x,
                    sample.force.z,
                    sample.moment.y,
                    sample.power,
                    s.spindle.center.x,
                    s.spindle.center.z,
                    s.speed,
                    s.vertical_speed,
                    s.spindle.angle,
                    s.omega,
                    s.drawbar_pull,
                    s.motor_torque,
                    s.spindle.work,
                ];
                let row = rows.next().unwrap();
                let expected: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
                assert_eq!(expected.len(), actual.len());
                for (i, (a, b)) in actual.into_iter().zip(expected).enumerate() {
                    let tol = if matches!(i,4..=7|14..=16) {
                        1e-7
                    } else {
                        1e-10
                    };
                    assert!(
                        (a - b).abs() < tol,
                        "{scenario} {step}:{sub} field {i}: {a} vs {b}"
                    );
                }
            }
            let s = rig.state();
            assert_eq!(s.deadline, Some(s.spindle.time));
            assert_eq!(s.terrain_time, sample.state.time);
            assert!(rig.advance(Chassis, DT).is_none());
            assert!(rig.advance(Terrain, DT * 2.).is_none());
            assert!(rig.synchronize(&road, DT).is_none());
            assert_eq!(rig.state(), s);
            let end = rig.advance(Terrain, DT).unwrap();
            assert_eq!(end.deadline, None);
            assert_eq!(end.terrain_impulse, impulse);
            assert!((end.tire_work - tire_work).abs() < 1e-10);
        }
        let expected = if scenario == 0 {
            (24..32).chain(47..48)
        } else {
            (20..29).chain(44..48)
        };
        assert_eq!(unloaded, expected.collect::<Vec<_>>());
    }
    assert!(rows.next().is_none());
}

#[test]
fn subcycling_keeps_snapshot_and_rounds_only_the_deadline() {
    let tire = FialaTire::from_json(TIRE).unwrap();
    let profile =
        SlipRig::new(tire, Vec3::Z * 0.30, SlipActuation::Linear(1.), 0., 0., 0.).unwrap();
    let mut rig = CarrierRig::new(profile, 300., 1., 0.).unwrap();
    let road = Terrain::flat(0., 0.8).unwrap();
    let air = Terrain::flat(-1., 0.8).unwrap();
    let first = rig.synchronize(&road, 0.3).unwrap();
    let s = rig.advance(Terrain, 0.3).unwrap();
    assert_eq!(s.terrain_impulse, -first.force * 0.3);
    for _ in 0..3 {
        rig.advance(Tire, 0.1).unwrap();
    }
    assert_eq!(rig.state().tire_time, 0.3);
    rig.advance(Chassis, 0.3).unwrap();
    assert_eq!(rig.synchronize(&air, DT).unwrap().force, Vec3::ZERO);
}
