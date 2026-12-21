//! Prescribed spindle exchange against ChVehicleCosimDBPRigImposedSlip and ChFialaTire.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    terrain::Terrain,
    wheel::{FialaTire, SlipActuation, SlipRig, WheelSpec},
};
const TIRE: &str = include_str!("../../data/vehicle/generic/tire/FialaTire.json");
const DT: f64 = 1. / 128.;

#[test]
fn imposed_slip_exchange_matches_chrono_and_mounted_wheel() {
    let mut road = Terrain::flat(-0.02, 0.75).unwrap();
    for (center, length, mu) in [
        (Vec3::new(-0.5, 0., 0.), 1., 0.5),
        (Vec3::new(0.125, 0., 1. / 256.), 0.25, 0.75),
    ] {
        road.add_patch(Frame::new(center, Quat::IDENTITY), length, 2., mu)
            .unwrap();
    }
    let mut rows = include_str!("wheel-rig.csv").lines();
    for (scenario, (command, slip)) in [
        (SlipActuation::Linear(2.5), 0.25),
        (SlipActuation::Angular(8.), -0.25),
    ]
    .into_iter()
    .enumerate()
    {
        let tire = FialaTire::from_json(TIRE).unwrap();
        let center = Vec3::new(-0.125, 0., 0.3099 - 0.01);
        let mut rig =
            SlipRig::new(tire.clone(), center, command, slip, 1. / 64., 1. / 16.).unwrap();
        let mut world = System::new(Vec3::ZERO);
        *world.wheel_terrain_mut() = road.clone();
        let id = world.add_body(Body::new(1., center).unwrap());
        let spec = WheelSpec {
            mass: 1.,
            inertia: Vec3::new(1., 1., 1.),
            radius: 0.,
            width: 0.,
        };
        let wheel = world.add_wheel(id, spec, 0., Some(tire)).unwrap();
        for step in 0..32 {
            let s = rig.synchronize(&road).unwrap();
            assert_eq!(s.state, rig.state());
            let body = world.body_mut(id).unwrap();
            body.position = s.state.center;
            body.velocity = Vec3::X * s.speed;
            body.angular_velocity = Vec3::Y * s.omega;
            let mounted = world.wheel_state(wheel).unwrap();
            assert_eq!(mounted.force, s.force);
            assert_eq!(mounted.moment, s.moment);
            let arm = s.contact.map_or(Vec3::ZERO, |c| c.point - s.state.center);
            assert_eq!(s.force + s.terrain_force, Vec3::ZERO);
            assert!((s.moment + s.terrain_moment + arm.cross(s.terrain_force)).norm() < 1e-10);
            assert!((s.power - s.patch_power).abs() < 1e-9);
            let end = rig.advance(DT).unwrap();
            assert_eq!(end.angle, s.state.angle + s.omega * DT);
            let actual = [
                scenario as f64,
                step as f64,
                s.state.time,
                s.state.center.x,
                s.speed,
                s.omega,
                s.slip,
                u8::from(s.contact.is_some()) as f64,
                s.contact.map_or(0., |c| c.depth),
                s.force.x,
                s.force.y,
                s.force.z,
                s.moment.x,
                s.moment.y,
                s.moment.z,
                s.power,
                s.patch_power,
                end.work,
            ];
            let row = rows.next().unwrap();
            assert_eq!(row.split(',').count(), actual.len());
            for (column, (a, b)) in actual.into_iter().zip(row.split(',')).enumerate() {
                assert!(
                    (a - b.parse::<f64>().unwrap()).abs() < 1e-9,
                    "{scenario}/{step} column {column}: {a} vs {b}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rejected_operations_preserve_pending_exchange() {
    let new = |slip| {
        SlipRig::new(
            FialaTire::from_json(TIRE).unwrap(),
            Vec3::Z * 0.3,
            SlipActuation::Linear(1.),
            slip,
            0.,
            0.,
        )
    };
    assert!(new(0.96).is_none());
    let mut rig = new(0.25).unwrap();
    let road = Terrain::flat(0., 0.5).unwrap();
    let air = Terrain::flat(-1., 0.5).unwrap();
    assert!(rig.advance(DT).is_none());
    rig.synchronize(&road).unwrap();
    rig.advance(DT).unwrap();
    let s = rig.synchronize(&road).unwrap();
    assert!(s.power < 0.);
    assert!(rig.synchronize(&air).is_none());
    for dt in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(rig.advance(dt).is_none());
    }
    assert_eq!(rig.state(), s.state);
    let end = rig.advance(DT).unwrap();
    assert_eq!(end.work, s.power * DT);
    assert!(rig.synchronize(&air).unwrap().contact.is_none());
    assert_eq!(rig.advance(DT).unwrap().work, end.work);
}
