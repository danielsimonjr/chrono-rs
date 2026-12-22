//! C++ ObsModTerrain, ChTire and the full VW TMeasy model, via tire-full.sh.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    terrain::{DiscMethod, Terrain},
    wheel::{TMeasyModel, WheelSpec},
};

const FULL: &str = include_str!("../../data/vehicle/VW_microbus/json/van_TMeasyTireFull.json");
const RIM: &str = r#"{"Type":"Wheel","Template":"Wheel","Mass":1,"Inertia":[1,1,1]}"#;

#[test]
fn collision_methods_match_chrono_over_tapered_mounds_and_trench() {
    let model = TMeasyModel::from_json(FULL).unwrap();
    let mut rows = include_str!("tire-obstacle.csv").lines();
    let mut peaks = [0_f64; 4];
    let scenes = [(160., 0.95, 0.1), (195., 0.145, 0.091), (175., 0.2, 0.038)];
    let methods = [
        DiscMethod::Single,
        DiscMethod::FourPoints,
        DiscMethod::Envelope,
    ];
    let mut counts = [[0; 3]; 3];
    for (scene, (angle, length, relief)) in scenes.into_iter().enumerate() {
        for (kind, method) in methods.into_iter().enumerate() {
            let mut world = System::new(Vec3::ZERO);
            let dimensions = world
                .wheel_terrain_mut()
                .add_obstacle(-0.0375 * Vec3::Z, angle, length, relief, 0.6875)
                .unwrap();
            let id = world.add_body(Body::new(10., Vec3::Z).unwrap());
            let wheel = world
                .add_tmeasy_wheel(id, WheelSpec::from_json(RIM).unwrap(), 0., model.clone())
                .unwrap();
            assert!(world.set_wheel_disc_method(wheel, method));
            for step in 0..24 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 31);
                assert_eq!(&row[..3], &[scene as f64, kind as f64, f64::from(step)]);
                assert!((dimensions.end_x - row[3]).abs() < 1e-14);
                assert!((dimensions.effective_length - row[4]).abs() < 1e-14);
                let body = world.body_mut(id).unwrap();
                body.position = Vec3::new(row[5], row[6], row[7]);
                body.orientation =
                    Quat::from_axis_angle(Vec3::Z, row[9]) * Quat::from_axis_angle(Vec3::X, row[8]);
                body.velocity = Vec3::new(row[10], row[11], row[12]);
                body.angular_velocity = body.orientation.rotate(row[13] * Vec3::Y);
                let road = world.wheel_terrain().sample(row[5], row[6]).unwrap();
                let k = world.tmeasy_kinematics(wheel).unwrap();
                assert_eq!(k.in_contact, row[19] < 0.376);
                counts[scene][kind] += usize::from(k.in_contact);
                let reported = world.tmeasy_reported_slip(wheel).unwrap();
                assert_eq!(
                    k.longitudinal_slip,
                    if k.in_contact { reported } else { 0. }
                );
                let state = world.wheel_state(wheel).unwrap();
                let saved = world.checkpoint().unwrap();
                world = System::from_checkpoint(&saved).unwrap();
                assert_eq!(world.checkpoint().unwrap(), saved);
                assert_eq!(world.wheel_terrain().sample(row[5], row[6]), Some(road));
                assert_eq!(world.tmeasy_reported_slip(wheel), Some(reported));
                world.step(0.002).unwrap();
                let [bx, by] = world.tmeasy_bristles(wheel).unwrap();
                let n = road.normal;
                let f = state.force;
                let m = state.moment;
                let actual = [
                    road.height,
                    road.friction,
                    n.x,
                    n.y,
                    n.z,
                    k.effective_radius,
                    reported,
                    k.internal_slip,
                    state.depth,
                    f.x,
                    f.y,
                    f.z,
                    m.x,
                    m.y,
                    m.z,
                    bx,
                    by,
                ];
                for (i, (&value, &target)) in actual.iter().zip(&row[14..]).enumerate() {
                    let group = match i {
                        0..=4 => 0,
                        5..=8 => 1,
                        9..=14 => 2,
                        _ => 3,
                    };
                    let error = (value - target).abs();
                    peaks[group] = peaks[group].max(error);
                    assert!(
                        error < [1e-13, 1e-12, 1e-9, 1e-13][group],
                        "scene {scene} method {kind} step {step} field {i}: {value} vs {target}"
                    );
                }
            }
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(counts, [[14, 14, 15], [15, 15, 16], [9, 9, 11]]);
    println!("ObsModTerrain peak errors (road, kinematics, wrench, bristles) {peaks:?}");
}

#[test]
fn obstacle_boundaries_and_validation() {
    let mut road = Terrain::default();
    let origin = Vec3::new(-2., 4., -0.5);
    for (angle, length, relief, mu) in [
        (90., 1., 0.1, 1.),
        (270., 1., 0.1, 1.),
        (f64::NAN, 1., 0.1, 1.),
        (160., -1., 0.1, 1.),
        (160., 1., -0.1, 1.),
        (160., 1., 0.1, -1.),
        (160., 1., f64::MAX, 1.),
        (160., 1., 0.1, f64::MAX),
    ] {
        assert!(road
            .add_obstacle(origin, angle, length, relief, mu)
            .is_none());
    }
    assert_eq!(road.sample(-1., 4.).unwrap().height, 0.);
    let d = road.add_obstacle(origin, 135., 2., 0.25, 0.6).unwrap();
    assert_eq!(d.end_x, 0.);
    assert!((d.effective_length - (1.5 + 0.5 * 2_f64.sqrt())).abs() < 1e-14);
    for (x, y, z) in [
        (-2., 4., -0.5),
        (-1., 4., -0.25),
        (-1., 6.5, -0.375),
        (-1., 1., -0.5),
        (-1., 7., -0.5),
        (0., 4., -0.5),
    ] {
        let s = road.sample(x, y).unwrap();
        assert!((s.height - z).abs() < 1e-14);
        assert_eq!(s.friction, f64::from(0.6_f32));
    }
    // Five-centimetre lookahead affects the normal before the ramp starts.
    assert!(road.sample(-2.01, 4.).unwrap().normal.x < -0.6);
    assert_eq!(road.sample(-2.06, 4.).unwrap().normal, Vec3::Z);
    road.add_plane(-0.3 * Vec3::Z, Vec3::Z, 0.25).unwrap();
    assert_eq!(road.sample(-1., 4.).unwrap().friction, f64::from(0.6_f32));
    assert_eq!(road.sample(-1., 6.5).unwrap().friction, 0.25);

    let mut trench = Terrain::default();
    let d = trench.add_obstacle(Vec3::ZERO, 225., 0., 0.25, 1.).unwrap();
    assert!((d.end_x - 0.6).abs() < 1e-14);
    assert!((trench.sample(0.3, 0.).unwrap().height + 0.25).abs() < 1e-14);
    let mut flat = Terrain::default();
    let d = flat.add_obstacle(Vec3::ZERO, 184., 0., 1., 0.).unwrap();
    assert_eq!((d.end_x, d.effective_length), (2., 2.));
    assert_eq!(flat.sample(1., 0.).unwrap().normal, Vec3::Z);
}
