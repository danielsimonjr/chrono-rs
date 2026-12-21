//! Installation checks against ChDoubleWishboneReduced::InitializeSide.
use chrono_rs::{
    axle::ReducedSpec,
    coupled::Couplings,
    joints::{Joint, Mode, Rotation},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
};

const FRONT: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json");
const REAR: &str =
    include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json");

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} vs {b:?}");
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10 * b.abs().max(1.), "{a} vs {b}");
}

#[test]
fn moving_chassis_mirrors_hardpoints_before_mount_offset_and_rotates_wheel_axes() {
    for (text, steer, lock_hubs) in [
        (FRONT, true, false),
        (REAR, false, false),
        (FRONT, true, true),
    ] {
        let mut spec = ReducedSpec::from_json(text).unwrap();
        if steer {
            spec.camber = -0.08;
            spec.toe = 0.03;
        }
        let mut world = System::new(Vec3::ZERO);
        let mut train = Train::default();
        let mut links = Couplings::default();
        let origin = Vec3::new(7., -2., 3.);
        let rotation = Quat::from_axis_angle(Vec3::Z, 1.1) * Quat::from_axis_angle(Vec3::Y, -0.4);
        let velocity = Vec3::new(5., 0.2, -0.6);
        let omega = Vec3::new(-1., 2., 0.5);
        let mut body = Body::new(1200., origin).unwrap();
        body.orientation = rotation;
        body.velocity = velocity;
        body.angular_velocity = omega;
        let chassis = world.add_body(body);
        let steering = steer.then(|| {
            // The tie-rod base is specified in the suspension frame, even
            // when its anchor must follow a separately oriented steering body.
            let mut rack = Body::new(5., origin + Vec3::X).unwrap();
            rack.orientation = Quat::from_axis_angle(Vec3::X, 0.3);
            rack.velocity = velocity + omega.cross(Vec3::X);
            rack.angular_velocity = omega;
            world.add_body(rack)
        });
        let location = Vec3::new(1.2, -0.3, 0.1);
        let spin = [4., -7.];
        let axle = spec
            .install_with_hubs(
                &mut world, &mut train, &mut links, chassis, location, spin, steering, lock_hubs,
            )
            .unwrap();
        close(axle.track, 2. * spec.spindle.com.y);
        let rods = [
            (spec.upper.front, spec.upper.upright),
            (spec.upper.back, spec.upper.upright),
            (spec.lower.front, spec.lower.upright),
            (spec.lower.back, spec.lower.upright),
            (spec.tierod[0], spec.tierod[1]),
        ];
        for (i, side) in [1., -1.].into_iter().enumerate() {
            let point =
                |p: Vec3| origin + rotation.rotate(location + Vec3::new(p.x, side * p.y, p.z));
            let spindle = world.body(axle.spindles[i]).unwrap();
            let upright = world.body(axle.uprights[i]).unwrap();
            near(spindle.position, point(spec.spindle.com));
            near(upright.position, point(spec.upright.com));
            for body in [spindle, upright] {
                near(
                    body.velocity,
                    velocity + omega.cross(body.position - origin),
                );
            }
            near(upright.angular_velocity, omega);
            near(
                upright.orientation.rotate(Vec3::Y),
                rotation.rotate(Vec3::Y),
            );
            // Chassis * Rz(toe) * Rx(camber), with negative angles on the left.
            let (sc, cc) = (-side * spec.camber).sin_cos();
            let (st, ct) = (-side * spec.toe).sin_cos();
            let axis = rotation.rotate(Vec3::new(-st * cc, ct * cc, sc));
            near(spindle.orientation.rotate(Vec3::Y), axis);
            near(spindle.angular_velocity, omega + spin[i] * axis);
            close(
                train.shafts[axle.shafts[i]].speed,
                -omega.dot(axis) - spin[i],
            );
            let Joint::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation: hub,
            } = world.joints[axle.hubs[i]]
            else {
                panic!("missing spindle hinge")
            };
            near(
                world.body(a).unwrap().point_to_world(local_a),
                spindle.position,
            );
            near(
                world.body(b).unwrap().point_to_world(local_b),
                spindle.position,
            );
            match (lock_hubs, hub) {
                (true, Rotation::LockRevolute { marker_a, marker_b }) => {
                    assert_eq!((a, b), (axle.spindles[i], axle.uprights[i]));
                    for marker in [
                        spindle.orientation * marker_a,
                        upright.orientation * marker_b,
                    ] {
                        near(marker.rotate(Vec3::X), spindle.orientation.rotate(Vec3::X));
                        near(marker.rotate(Vec3::Z), -axis);
                    }
                }
                (false, Rotation::Hinge { axis_a, .. }) => {
                    assert_eq!((a, b), (axle.uprights[i], axle.spindles[i]));
                    close(upright.orientation.rotate(axis_a).dot(axis).abs(), 1.);
                }
                _ => panic!("unexpected spindle joint"),
            }

            for (j, (base, end)) in rods.into_iter().enumerate() {
                let Joint::DistanceAt {
                    a,
                    b,
                    local_a,
                    local_b,
                    length,
                    mode: Mode::Rod,
                } = world.joints[axle.rods[i][j]]
                else {
                    panic!("missing suspension rod")
                };
                assert_eq!(
                    a,
                    if j == 4 {
                        steering.unwrap_or(chassis)
                    } else {
                        chassis
                    }
                );
                assert_eq!(b, axle.uprights[i]);
                near(world.body(a).unwrap().point_to_world(local_a), point(base));
                near(upright.point_to_world(local_b), point(end));
                close(length, (base - end).norm());
            }
            let shock = world.spring_state(axle.shocks[i]).unwrap();
            let length = (spec.shock.chassis - spec.shock.upright).norm();
            close(shock.length, length);
            close(shock.velocity, 0.);
            close(
                shock.force,
                spec.shock.stiffness * (spec.shock.rest_length - length),
            );
            // Rotating only the upright probes the shock anchor offset,
            // which the rest length alone cannot distinguish.
            let arm = point(spec.shock.upright) - upright.position;
            let direction = (point(spec.shock.upright) - point(spec.shock.chassis)) / length;
            world.body_mut(axle.uprights[i]).unwrap().angular_velocity += Vec3::X;
            close(
                world.spring_state(axle.shocks[i]).unwrap().velocity,
                Vec3::X.cross(arm).dot(direction),
            );
        }
    }
}

#[test]
fn invalid_mount_or_steering_leaves_existing_suspension_unchanged() {
    let mut world = System::new(Vec3::ZERO);
    let mut train = Train::default();
    let mut links = Couplings::default();
    let chassis = world.add_body(Body::new(1200., Vec3::ZERO).unwrap());
    let spec = ReducedSpec::from_json(FRONT).unwrap();
    spec.install(
        &mut world,
        &mut train,
        &mut links,
        chassis,
        Vec3::X,
        [1., 2.],
        None,
    )
    .unwrap();
    let missing = world.bodies().len();
    let before = links.checkpoint(&world, &train).unwrap();
    // An out-of-range steering ID must not resolve to a body being added.
    for (id, location, spin, steering) in [
        (chassis, -Vec3::X, [0.; 2], Some(missing)),
        (missing, -Vec3::X, [0.; 2], None),
        // A finite offset can still collapse the rod endpoints during assembly.
        (chassis, Vec3::new(1e18, 1e18, 1e18), [0.; 2], None),
        (chassis, Vec3::new(0., f64::NAN, 0.), [0.; 2], None),
        (chassis, -Vec3::X, [1., f64::INFINITY], None),
    ] {
        assert!(spec
            .install(&mut world, &mut train, &mut links, id, location, spin, steering)
            .is_none());
        assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
    }
}
