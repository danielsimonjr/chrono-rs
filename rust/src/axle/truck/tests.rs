use super::*;
use crate::{
    joints::{Rotation, Solver},
    math::Frame,
    physics::Body,
    steering::{set_steering, RotarySpec},
};

macro_rules! fixture {
    ($path:literal) => {
        include_str!(concat!("../../../../data/vehicle/", $path, ".json"))
    };
}

const FRONT: &str = fixture!("MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle");
const REAR: &str = fixture!("MAN/suspension/MAN_5t_RearSolidThreeLinkAxle");

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut base = Body::new(5000., Vec3::ZERO).unwrap();
    base.fixed = true;
    world.add_body(base);
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn man_and_truck_parts_keep_their_track_and_linkage() {
    // Tabulated spring forces at 0.1 and 0.2 m of compression.
    for (file, steered, track, first, second) in [
        (FRONT, true, 2.07, 13501.1, 36906.3),
        (REAR, false, 2.07, 24105.4, 60643.1),
        (
            fixture!("MAN/suspension/MAN_7t_RearSolidThreeLinkAxle"),
            false,
            2.07,
            18064.3,
            45445.3,
        ),
        (
            fixture!("MAN/suspension/MAN_10t_Front1SolidThreeLinkAxle"),
            true,
            2.07,
            10117.6,
            27657.2,
        ),
        (
            fixture!("MAN/suspension/MAN_10t_Front2SolidThreeLinkAxle"),
            true,
            2.07,
            10117.6,
            27657.2,
        ),
        (
            fixture!("truck/json/truck_FrontSolidThreeLinkAxle"),
            true,
            2.37,
            13501.1,
            36906.3,
        ),
        (
            fixture!("truck/json/truck_RearSolidThreeLinkAxle"),
            false,
            2.37,
            18064.3,
            45445.3,
        ),
    ] {
        let (mut world, mut train, mut links) = setup();
        let spec = TruckSpec::from_json(file).unwrap();
        let axle = spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                0,
                Vec3::ZERO,
                [2., -3.],
                None,
            )
            .unwrap();
        assert_eq!(axle.steering.is_some(), steered);
        assert_eq!(world.bodies().len(), if steered { 13 } else { 7 });
        assert_eq!(world.joints.len(), if steered { 17 } else { 8 });
        assert_eq!(axle.track, track);
        assert_eq!(axle.shafts.map(|i| train.shafts[i].speed), [-2., 3.]);
        for id in axle.springs {
            let state = world.spring_state(id).unwrap();
            let extension = state.length - spec.spring.law.rest_length;
            let force = first + (-10. * extension - 1.) * (second - first);
            assert!((state.force - force).abs() < 1e-7);
        }
        assert!(axle
            .shocks
            .iter()
            .all(|&id| world.spring_state(id).unwrap().force == 0.));
        links.step(&mut world, &mut train, 1e-4).unwrap();
        assert!(world.body(axle.tube).unwrap().velocity.z < 0.);
    }
}

#[test]
fn invalid_geometry_inertia_and_mismatched_templates_are_rejected() {
    // The two MTV files have zero moments around both X and Z.
    for mtv in [
        fixture!("mtv/suspension/MTV_SolidThreeLinkAxleF"),
        fixture!("mtv/suspension/MTV_SolidThreeLinkAxleR"),
    ] {
        assert!(TruckSpec::from_json(mtv).is_none());
        let corrected = mtv.replace("[ 0.0, 1.035, 0.0 ]", "[0.6,1.035,0.6]");
        assert!(TruckSpec::from_json(&corrected).is_some());
    }
    for invalid in [
        FRONT.replace("SolidBellcrankThreeLinkAxle", "SolidThreeLinkAxle"),
        FRONT.replace("0.853748866, -0.10", "0.836251134, 0.10"),
        FRONT.replace("0.741, -0.217, 0.089", "0.045, 0.256, 0.153"),
        FRONT.replace("-0.273, 0.042", "-0.236, 0.800"),
        FRONT.replace("0.871, 0.420, 0.165", "0.125, 0.420, 0.260"),
        FRONT.replace("0.38,", "0.71,"),
        FRONT.replace("145.6", "-1"),
        FRONT.replace("1.138, 0.270, 0.115", "0.115, 0.490, -0.090"),
        FRONT.replace(r#""Mass": 25.0"#, r#""Mass": 25.0, "Bushing Data": {}"#),
    ] {
        assert_ne!(invalid, FRONT);
        assert!(TruckSpec::from_json(&invalid).is_none());
    }
}

#[test]
fn rotated_triangle_and_links_follow_chassis_and_world_reference_axes() {
    for file in [FRONT, REAR] {
        let mut spec = TruckSpec::from_json(file).unwrap();
        spec.toe = -0.02;
        spec.camber = 0.03;
        let (mut world, mut train, mut links) = setup();
        let base = world.body_mut(0).unwrap();
        base.fixed = false;
        base.position = Vec3::new(-1., 5., -0.5);
        base.velocity = Vec3::new(2., 1., 0.5);
        base.angular_velocity = Vec3::new(-1., 1., 0.2);
        base.orientation = Quat::from_axis_angle(Vec3::X, 0.45);
        let pos = Vec3::new(1., 0.5, -0.1);
        let axle = spec
            .install(&mut world, &mut train, &mut links, 0, pos, [0., 0.], None)
            .unwrap();
        let body = |id| world.body(id).unwrap();
        let point = |p| body(0).point_to_world(pos + p);
        let direction = |d| body(0).direction_to_world(d);
        let anchor = |id: usize, pair, p| {
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation,
            } = world.joints[id]
            else {
                panic!()
            };
            assert_eq!((a, b), pair);
            near(body(a).point_to_world(local_a), point(p));
            near(body(b).point_to_world(local_b), point(p));
            rotation
        };
        let pivot = mirror(spec.triangle.chassis, 0.);
        let tip = mirror(spec.triangle.axle, 0.);
        let triangle = body(axle.triangle);
        near(triangle.position, point((pivot + tip) * 0.5));
        near(triangle.velocity, body(0).velocity_at(triangle.position));
        let Rotation::Hinge { axis_a, .. } = anchor(axle.triangle_hinge, (axle.triangle, 0), pivot)
        else {
            panic!()
        };
        near(axis_a, -Vec3::Y);
        assert_eq!(
            anchor(axle.triangle_ball, (axle.triangle, axle.tube), tip),
            Rotation::Free
        );

        for (i, side) in [1., -1.].into_iter().enumerate() {
            let m = |p| mirror(p, side);
            let link = axle.links[i];
            assert_eq!(
                anchor(axle.balls[i], (link, axle.tube), m(spec.link.axle)),
                Rotation::Free
            );
            let Rotation::Universal { axis_a, axis_b } =
                anchor(axle.universals[i], (link, 0), m(spec.link.chassis))
            else {
                panic!()
            };
            let z = direction(m(spec.link.chassis - spec.link.axle)).normalized();
            let y = z.cross(Vec3::Y).normalized();
            near(body(link).direction_to_world(axis_a), y.cross(z));
            near(direction(axis_b), y);

            let wheel = body(axle.spindles[i]);
            let aligned = body(0).orientation
                * Quat::from_axis_angle(Vec3::Z, -side * spec.toe)
                * Quat::from_axis_angle(Vec3::X, -side * spec.camber);
            if let Some(s) = axle.steering {
                let data = spec.steering.unwrap();
                near(wheel.direction_to_world(Vec3::Y), direction(Vec3::Y));
                near(
                    body(s.knuckles[i]).direction_to_world(Vec3::Y),
                    aligned.rotate(Vec3::Y),
                );
                assert_eq!(
                    anchor(
                        s.knuckle_balls[i],
                        (s.tierods[i], s.knuckles[i]),
                        m(data.knuckle_tierod)
                    ),
                    Rotation::Free
                );
                assert_eq!(
                    anchor(
                        s.bell_balls[i],
                        (s.tierods[i], s.bell_crank),
                        m(data.bell_tierod)
                    ),
                    Rotation::Free
                );
            } else {
                near(wheel.direction_to_world(Vec3::Y), aligned.rotate(Vec3::Y));
            }
        }
        if let Some(s) = axle.steering {
            let data = spec.steering.unwrap();
            assert_eq!(
                anchor(s.draglink_ball, (s.draglink, 0), data.draglink_steering),
                Rotation::Free
            );
            let Rotation::Universal { axis_a, axis_b } = anchor(
                s.draglink_universal,
                (s.draglink, s.bell_crank),
                data.draglink_bell,
            ) else {
                panic!()
            };
            let z = direction(data.draglink_steering - data.draglink_bell).normalized();
            let y = z.cross(Vec3::Z).normalized();
            near(body(s.draglink).direction_to_world(axis_a), y.cross(z));
            near(body(s.bell_crank).direction_to_world(axis_b), y);
        }
    }
}

#[test]
fn rotary_arm_drives_both_knuckles_and_replays() {
    let (mut world, mut train, mut links) = setup();
    let arm = RotarySpec::from_json(fixture!("MAN/steering/MAN_5t_RotaryArm"))
        .unwrap()
        .install(&mut world, 0, Frame::IDENTITY)
        .unwrap();
    let spec = TruckSpec::from_json(FRONT).unwrap();
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            Some(arm.link),
        )
        .unwrap();
    let s = axle.steering.unwrap();
    let Joint::Anchored { a, b, local_b, .. } = world.joints[s.draglink_ball] else {
        panic!()
    };
    assert_eq!((a, b), (s.draglink, arm.link));
    near(local_b, arm.draglink);
    let initial = links.checkpoint(&world, &train).unwrap();
    let (mut copy, mut bodies, mut shafts) = Couplings::restore(&initial).unwrap();
    for i in 1..=12 {
        let input = f64::from(i) * 0.0002;
        assert!(set_steering(&mut world, arm.actuator, input));
        assert!(set_steering(&mut bodies, arm.actuator, input));
        links.step(&mut world, &mut train, 1e-4).unwrap();
        copy.step(&mut bodies, &mut shafts, 1e-4).unwrap();
    }
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        copy.checkpoint(&bodies, &shafts).unwrap()
    );
    let yaw = |id| world.body(id).unwrap().direction_to_world(Vec3::X).y;
    let [left, right] = s.knuckles.map(yaw);
    assert!(
        left.abs() > 1e-5 && right.abs() > 1e-5 && left * right > 0.,
        "{left}, {right}"
    );
    assert!(yaw(s.bell_crank).abs() > 1e-5);
}

#[test]
fn failed_install_leaves_existing_bodies_shafts_and_couplings_unchanged() {
    let (mut world, mut train, mut links) = setup();
    let front = TruckSpec::from_json(FRONT).unwrap();
    let rear = TruckSpec::from_json(REAR).unwrap();
    front
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None,
        )
        .unwrap();
    let initial = links.checkpoint(&world, &train).unwrap();
    for (spec, steering, spin) in [
        (&rear, Some(0), [0.; 2]),
        (&front, Some(9999), [0.; 2]),
        (&rear, None, [0., f64::NAN]),
    ] {
        assert!(spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                0,
                Vec3::X,
                spin,
                steering
            )
            .is_none());
    }
    // Orient one valid longitudinal link along world Y. Its universal
    // frame becomes singular after the trial assembly has already begun.
    let mut singular = rear;
    singular.link.chassis = singular.link.axle + Vec3::X;
    let mut rotated = Body::new(1000., Vec3::ZERO).unwrap();
    rotated.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
    assert_eq!(links.checkpoint(&world, &train).unwrap(), initial);
    let id = world.add_body(rotated);
    let extra = links.checkpoint(&world, &train).unwrap();
    assert!(singular.valid());
    assert!(singular
        .install(
            &mut world,
            &mut train,
            &mut links,
            id,
            Vec3::ZERO,
            [0.; 2],
            None
        )
        .is_none());
    assert_eq!(links.checkpoint(&world, &train).unwrap(), extra);
}
