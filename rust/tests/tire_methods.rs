//! Mounted tire contact methods on the ramp, plateau and edge from tire-tmeasy.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    terrain::DiscMethod,
    wheel::{FialaTire, TMeasyTire, WheelSpec},
};

const RIM: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const FIALA: &str = include_str!("../../data/vehicle/generic/tire/FialaTire.json");
const TMEASY: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json");
const METHODS: [DiscMethod; 3] = [
    DiscMethod::Single,
    DiscMethod::FourPoints,
    DiscMethod::Envelope,
];

#[test]
fn cambered_mounts_match_chrono_across_drop() {
    let mut rows = include_str!("tire-methods.csv").lines();
    let mut counts = [[0; 3]; 2];
    for (model, hits) in counts.iter_mut().enumerate() {
        for (kind, method) in METHODS.into_iter().enumerate() {
            let mut world = System::new(Vec3::ZERO);
            *world.wheel_terrain_mut() = chrono_rs::terrain::Terrain::flat(0., 0.75).unwrap();
            world
                .wheel_terrain_mut()
                .add_heightfield(
                    Vec3::ZERO,
                    1.,
                    2.,
                    3,
                    vec![0., 0.125, 0.125, 0., 0.125, 0.125],
                    0.375,
                )
                .unwrap();
            let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
            let rim = WheelSpec::from_json(RIM).unwrap();
            let wheel = if model == 0 {
                world.add_wheel(id, rim, 0., Some(FialaTire::from_json(FIALA).unwrap()))
            } else {
                world.add_tmeasy_wheel(id, rim, 0., TMeasyTire::from_json(TMEASY).unwrap())
            }
            .unwrap();
            assert_eq!(world.wheel_disc_method(wheel), Some(DiscMethod::Single));
            assert!(world.set_wheel_disc_method(wheel, method));
            for step in 0..25 {
                let r: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 19);
                assert_eq!(&r[..3], &[model as f64, kind as f64, f64::from(step)]);
                let body = world.body_mut(id).unwrap();
                body.position = Vec3::new(r[3], 0., r[4]);
                body.orientation = Quat::from_axis_angle(Vec3::X, r[5]);
                body.velocity = Vec3::new(r[6], r[7], r[8]);
                body.angular_velocity = body.orientation.rotate(r[9] * Vec3::Y);
                let saved = world.checkpoint().unwrap();
                let mut replay = System::from_checkpoint(&saved).unwrap();
                assert_eq!(replay.wheel_disc_method(wheel), Some(method));
                let state = world.wheel_state(wheel).unwrap();
                if state.depth > 0. {
                    hits[kind] += 1;
                }
                world.step(0.001).unwrap();
                replay.step(0.001).unwrap();
                assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
                let b = world.tmeasy_bristles(wheel).unwrap_or_default();
                let actual = [
                    state.depth,
                    state.force.x,
                    state.force.y,
                    state.force.z,
                    state.moment.x,
                    state.moment.y,
                    state.moment.z,
                    b[0],
                    b[1],
                ];
                for (i, (&a, &e)) in actual.iter().zip(&r[10..]).enumerate() {
                    let tol = if i == 0 || i >= 7 { 1e-13 } else { 1e-9 };
                    assert!(
                        (a - e).abs() < tol,
                        "model {model} method {kind} step {step} column {i}: {a} vs {e}"
                    );
                }
            }
        }
    }
    assert_eq!(counts, [[12, 12, 16], [13, 13, 17]]);
    assert!(rows.next().is_none());
}

#[test]
fn switching_is_per_wheel_and_preserves_history() {
    let mut world = System::new(Vec3::ZERO);
    let mut spindle = Body::new(10., 0.45 * Vec3::Z).unwrap();
    spindle.velocity = 0.1 * Vec3::X;
    let id = world.add_body(spindle);
    let rim = WheelSpec::from_json(RIM).unwrap();
    let a = world
        .add_tmeasy_wheel(id, rim, 0., TMeasyTire::from_json(TMEASY).unwrap())
        .unwrap();
    let b = world
        .add_wheel(id, rim, 0., Some(FialaTire::from_json(FIALA).unwrap()))
        .unwrap();
    let c = world.add_wheel(id, rim, 0., None).unwrap();
    world.step(0.001).unwrap();
    let saved = world.checkpoint().unwrap();
    let before = world.tmeasy_bristles(a).unwrap();
    assert!(before[0] > 0.);
    assert!(world.set_wheel_disc_method(a, DiscMethod::Envelope));
    assert_eq!(world.tmeasy_bristles(a), Some(before));
    assert_eq!(world.wheel_disc_method(b), Some(DiscMethod::Single));
    for invalid in [c, usize::MAX] {
        assert_eq!(world.wheel_disc_method(invalid), None);
        assert!(!world.set_wheel_disc_method(invalid, DiscMethod::FourPoints));
    }
    assert!(world.set_wheel_disc_method(a, DiscMethod::Single));
    assert_eq!(saved, world.checkpoint().unwrap());
    let offset = saved.windows(4).position(|s| s == b"WH01").unwrap() + 4 + 4 + 4 + 8;
    for invalid in [4, 7, 14, 0xfe] {
        let mut bytes = saved.clone();
        bytes[offset] = invalid;
        assert!(System::from_checkpoint(&bytes).is_none());
    }
}
