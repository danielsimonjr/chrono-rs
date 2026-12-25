use super::*;
use crate::{
    chassis::ChassisSpec,
    joints::Rotation,
    math::{Frame, Quat},
};

const BALANCER: &str = include_str!("../../../../data/vehicle/mtv/chassis/MTV_Balancer.json");
const REAR: &str = include_str!("../../../../data/vehicle/mtv/chassis/MTV_RearChassis.json");
const LOCATION: Vec3 = Vec3::new(-4.1, 0., 0.26);

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

fn scene(frame: Frame, fixed: bool) -> (System, Chassis) {
    let mut world = System::default();
    let chassis = ChassisSpec::from_json(REAR)
        .unwrap()
        .install(&mut world, frame, 0., fixed)
        .unwrap();
    (world, chassis)
}

#[test]
fn pivots_and_motion_follow_the_rear_reference_frame() {
    let frame = Frame::new(
        Vec3::new(5., -2., 1.),
        Quat::from_axis_angle(Vec3::new(1., 2., -3.), 1.2),
    );
    let (mut world, chassis) = scene(frame, false);
    let base = world.body_mut(chassis.body).unwrap();
    base.velocity = Vec3::new(2., -0.5, 0.1);
    base.angular_velocity = Vec3::new(-0.3, 0.1, 0.5);
    // Offset the pivot and skew the pin to distinguish the two reflected axes.
    let mut spec = BalancerSpec::from_json(BALANCER).unwrap();
    spec.pin = Vec3::new(0.1, 0.55, -0.05);
    spec.direction = Vec3::new(1., 2., 0.5);
    let balancer = spec.install(&mut world, chassis, LOCATION).unwrap();
    let base = world.body(chassis.body).unwrap();
    assert_eq!(world.bodies().len(), 3);
    assert_eq!(world.joints.len(), 4);
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let beam = world.body(balancer.beams[i]).unwrap();
        let center = frame.transform_point(LOCATION + Vec3::new(0., side * 0.529, 0.));
        assert_eq!(beam.mass(), 50.);
        near(beam.inertia, Vec3::new(0.052, 8.177, 8.208));
        near(beam.position, center);
        near(
            beam.direction_to_world(Vec3::X),
            frame.rotation.rotate(Vec3::X),
        );
        near(beam.velocity, base.velocity_at(center));
        near(beam.angular_velocity, base.angular_velocity);
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation: Rotation::LockRevolute { marker_a, marker_b },
        } = world.joints[balancer.hinges.unwrap()[i]]
        else {
            panic!();
        };
        assert_eq!((a, b), (balancer.beams[i], chassis.body));
        let pivot = frame.transform_point(LOCATION + Vec3::new(0.1, side * 0.55, -0.05));
        let axis = frame
            .rotation
            .rotate(Vec3::new(1., side * 2., 0.5).normalized());
        near(beam.point_to_world(local_a), pivot);
        near(base.point_to_world(local_b), pivot);
        near(beam.direction_to_world(marker_a.rotate(Vec3::Z)), axis);
        near(base.direction_to_world(marker_b.rotate(Vec3::Z)), axis);
        let Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            mode: Mode::MaxDistance,
        } = world.joints[balancer.limits.unwrap()[i]]
        else {
            panic!();
        };
        assert_eq!((a, b), (balancer.beams[i], chassis.body));
        let anchor = beam.point_to_world(local_a);
        near(base.point_to_world(local_b), anchor);
        let lever = anchor - pivot;
        assert!(lever.dot(axis).abs() < 1e-12);
        assert!((length - 2. * lever.norm() * 0.07_f64.sin()).abs() < 1e-12);
    }
}

#[test]
fn beams_pitch_independently_until_stopped_then_reverse_freely() {
    let spec = BalancerSpec::from_json(BALANCER).unwrap();
    assert_eq!(spec.maximum_pitch, 0.14);
    for sign in [1., -1.] {
        let (mut world, chassis) = scene(Frame::IDENTITY, true);
        let balancer = spec.install(&mut world, chassis, LOCATION).unwrap();
        let axes = [Vec3::Y * sign, Vec3::Y * -sign];
        for (id, axis) in balancer.beams.into_iter().zip(axes) {
            world.body_mut(id).unwrap().angular_velocity = axis * 2.;
        }
        for step in 1..=80 {
            world.step(0.001).unwrap();
            for (id, axis) in balancer.beams.into_iter().zip(axes) {
                let beam = world.body(id).unwrap();
                let tip = beam.direction_to_world(Vec3::X);
                let pitch = tip.dot(axis.cross(Vec3::X)).atan2(tip.x);
                let expected = (step as f64 * 0.002).min(spec.maximum_pitch);
                // On the first contact step the linearized chord is slightly
                // longer than the true chord, stopping just shy of the limit.
                let tolerance = if step == 70 { 1e-7 } else { 1e-9 };
                assert!((pitch - expected).abs() < tolerance, "step {step}: {pitch}");
                assert!(pitch <= spec.maximum_pitch + 1e-9);
            }
        }
        for (id, axis) in balancer.beams.into_iter().zip(axes) {
            let beam = world.body_mut(id).unwrap();
            near(beam.angular_velocity, Vec3::ZERO);
            beam.angular_velocity = -axis;
        }
        world.step(0.001).unwrap();
        for (id, axis) in balancer.beams.into_iter().zip(axes) {
            near(world.body(id).unwrap().angular_velocity, -axis);
        }
    }
}

#[test]
fn pin_defaults_and_malformed_data() {
    let default_pin = BALANCER.replace(",\n        \"Pin Direction\":  [0, 1, 0]", "");
    assert_ne!(default_pin, BALANCER);
    assert_eq!(
        BalancerSpec::from_json(&default_pin).unwrap().direction,
        Vec3::Y
    );
    for (old, new) in [
        ("Subchassis", "Suspension"),
        ("0.052", "0"),
        ("1.4,", "-1.4,"),
        ("[0, 1, 0]", "[0, 0, 0]"),
        ("[0, 1, 0]", "false"),
        (
            "\"Pin Direction\"",
            "\"Bushing Data\": {}, \"Pin Direction\"",
        ),
        ("0.14", "0"),
        ("0.14", "3.141592653589793"),
        ("0.14", "3.1415926535"), // Chord rounds to a full diameter.
    ] {
        let bad = BALANCER.replace(old, new);
        assert_ne!(bad, BALANCER);
        assert!(BalancerSpec::from_json(&bad).is_none(), "{bad}");
    }
}

#[test]
fn invalid_mounts_and_second_side_overflow_are_atomic() {
    let (mut world, chassis) = scene(Frame::IDENTITY, false);
    let before = world.checkpoint().unwrap();
    let mut spec = BalancerSpec::from_json(BALANCER).unwrap();
    let mut invalid = chassis;
    invalid.body = usize::MAX;
    assert!(spec.install(&mut world, invalid, LOCATION).is_none());
    invalid = chassis;
    invalid.reference.rotation = Quat::new(0., 0., 0., 0.);
    assert!(spec.install(&mut world, invalid, LOCATION).is_none());
    assert!(spec
        .install(&mut world, chassis, Vec3::Y * f64::NAN)
        .is_none());
    spec.com = Vec3::Y * 1e308;
    spec.pin = spec.com;
    // Offsets cancel on the first side. The second mirrored COM overflows.
    assert!(spec.install(&mut world, chassis, -spec.com).is_none());
    assert_eq!(world.checkpoint().unwrap(), before);
}

#[test]
fn composite_inertia_in_the_subchassis_frame() {
    let frame = Frame::new(
        Vec3::new(5., -2., 1.),
        Quat::from_axis_angle(Vec3::new(1., 2., -3.), 1.2),
    );
    let (mut world, chassis) = scene(frame, false);
    let spec = BalancerSpec::from_json(BALANCER).unwrap();
    let balancer = spec.install(&mut world, chassis, LOCATION).unwrap();
    let total = balancer
        .inertia_properties(&world, chassis, LOCATION)
        .unwrap();
    // Mirrored beams: the composite COM lies on the X-Z plane and each beam
    // adds m y^2 about X and Z by the parallel axis theorem.
    assert_eq!(total.mass, 2. * spec.mass);
    near(total.com, Vec3::new(spec.com.x, 0., spec.com.z));
    let shift = 2. * spec.mass * spec.com.y * spec.com.y;
    let expected = [
        [2. * spec.inertia.x + shift, 0., 0.],
        [0., 2. * spec.inertia.y, 0.],
        [0., 0., 2. * spec.inertia.z + shift],
    ];
    for (row, target) in total.inertia.iter().zip(expected) {
        for (value, target) in row.iter().zip(target) {
            assert!((value - target).abs() < 1e-9, "{value} vs {target}");
        }
    }
    // An unknown handle or a nonfinite location is rejected.
    assert!(balancer
        .inertia_properties(&world, chassis, Vec3::X * f64::NAN)
        .is_none());
    let mut missing = balancer;
    missing.beams[1] = 99;
    assert!(missing
        .inertia_properties(&world, chassis, LOCATION)
        .is_none());
}
