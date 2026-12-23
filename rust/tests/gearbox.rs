//! Shaft pairs coupled to straight and angled rigid gearbox housings.
use chrono_rs::{
    coupled::{Coupling, Couplings},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, Link, MotorMode, Shaft},
};

const DT: f64 = 0.125;

fn shaft(inertia: f64, speed: f64) -> Shaft {
    Shaft {
        inertia,
        speed,
        angle: 0.,
        torque: 0.,
        fixed: false,
    }
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-7, "{a:?} vs {b:?}");
}

fn gear(ratio: f64, axis: Vec3, output_axis: Option<Vec3>) -> Coupling {
    Coupling::Gearbox {
        a: 0,
        b: 1,
        body: 0,
        ratio,
        axis,
        output_axis,
    }
}

#[test]
fn tilted_free_housing_matches_the_analytical_projection_and_energy_balance() {
    let q = Quat::from_axis_angle(Vec3::new(2., 1., -1.), 0.8);
    let ratio = -0.75;
    let input = Vec3::new(3., 4., 0.);
    let unit = Vec3::new(0.6, 0.8, 0.);
    for (output, h) in [
        (None, (1. - ratio) * unit),
        (Some(2. * Vec3::Z), ratio * unit - Vec3::Z),
    ] {
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        let mut housing = Body::new(7., Vec3::Y).unwrap();
        housing.inertia = Vec3::new(2., 3., 4.);
        housing.orientation = q;
        world.add_body(housing);
        let mut train = Train {
            shafts: vec![shaft(2., 4.), shaft(3., -1.)],
            ..Train::default()
        };
        let mut links = Couplings::default();
        let id = links
            .add(gear(ratio, input, output), &world, &train)
            .unwrap();
        assert_eq!(links.gearbox_reactions(id), None);
        links.step(&mut world, &mut train, DT).unwrap();

        // Project the initial velocity onto [r, -1, h] with inverse
        // inertia expressed in the housing's local principal axes.
        let inverse_h = Vec3::new(h.x / 2., h.y / 3., h.z / 4.);
        let inverse = ratio * ratio / 2. + 1. / 3. + h.dot(inverse_h);
        let slip = ratio * 4. + 1.;
        let impulse = -slip / inverse;
        let a = train.shafts[0].speed;
        let b = train.shafts[1].speed;
        close(a, 4. + ratio * impulse / 2.);
        close(b, -1. - impulse / 3.);
        let omega = inverse_h * impulse;
        near(world.body(0).unwrap().angular_velocity, q.rotate(omega));
        near(world.body(0).unwrap().velocity, Vec3::ZERO);
        close(ratio * a - b + h.dot(omega), 0.);
        let (ta, tb, th) = links.gearbox_reactions(id).unwrap();
        close(ta, ratio * impulse / DT);
        close(tb, -impulse / DT);
        near(th, h * (impulse / DT));
        close(ta * a + tb * b + th.dot(omega), 0.);
        // Instantaneous locking removes the kinetic energy in the
        // initial slip mode. The constraint does no work after locking.
        let before = 0.5 * (2. * 16. + 3.);
        let after = 0.5 * (2. * a * a + 3. * b * b + impulse * h.dot(omega));
        close(before - after, 0.5 * slip * slip / inverse);
    }
}

#[test]
fn two_fixed_shafts_react_to_an_applied_housing_torque() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut case = Body::new(1., Vec3::ZERO).unwrap();
    case.apply_torque(Vec3::new(2., 0., 8.));
    world.add_body(case);
    let mut train = Train {
        shafts: vec![shaft(1., 0.); 2],
        ..Train::default()
    };
    for shaft in &mut train.shafts {
        shaft.fixed = true;
    }
    let mut links = Couplings::default();
    let id = links.add(gear(-1., Vec3::Z, None), &world, &train).unwrap();
    links.step(&mut world, &mut train, DT).unwrap();
    // The housing coefficient 2Z locks only the axial rotation.
    near(world.body(0).unwrap().angular_velocity, 2. * DT * Vec3::X);
    let (ta, tb, th) = links.gearbox_reactions(id).unwrap();
    close(ta, 4.);
    close(tb, 4.);
    near(th, -8. * Vec3::Z);
}

#[test]
fn motor_sees_shaft_and_rigid_output_inertia_through_a_fixed_housing() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    world.add_body(base);
    let mut rotor = Body::new(2., Vec3::X).unwrap();
    rotor.inertia = Vec3::new(1., 2., 3.);
    world.add_body(rotor);
    let mut train = Train {
        shafts: vec![shaft(1., 0.), shaft(2., 0.), shaft(1., 0.)],
        ..Train::default()
    };
    train.shafts[2].fixed = true;
    let drive = Link::motor(0, 2, MotorMode::Speed, 2., None, &train.shafts).unwrap();
    train.links.push(drive);
    let mut links = Couplings::default();
    let output = links
        .add(
            Coupling::Rotation {
                body: 1,
                shaft: 1,
                axis: Vec3::Z,
            },
            &world,
            &train,
        )
        .unwrap();
    let gearbox = links.add(gear(0.5, Vec3::Z, None), &world, &train).unwrap();
    links.step(&mut world, &mut train, DT).unwrap();
    // Motor inertia is 1 + (2+3)/4, with input acceleration 16 rad/s².
    close(train.reactions[0], 36.);
    close(train.shafts[0].speed, 2.);
    close(train.shafts[1].speed, 1.);
    near(world.body(1).unwrap().angular_velocity, Vec3::Z);
    close(links.reactions[output], -24.);
    assert_eq!(links.gearbox_reactions(output), None);
    let (ta, tb, th) = links.gearbox_reactions(gearbox).unwrap();
    close(ta, -20.);
    close(tb, 40.);
    near(th, -20. * Vec3::Z);
    assert_eq!(links.gearbox_reactions(usize::MAX), None);
}

#[test]
fn one_grounded_port_allows_the_case_to_drive_the_other_shaft() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut case = Body::new(1., Vec3::ZERO).unwrap();
    case.angular_velocity = 5. * Vec3::Z;
    world.add_body(case);
    let mut train = Train {
        shafts: vec![shaft(1., 0.); 2],
        ..Train::default()
    };
    train.shafts[0].fixed = true;
    let mut links = Couplings::default();
    let id = links.add(gear(0.5, Vec3::Z, None), &world, &train).unwrap();
    // B must rotate at half the case speed. Their combined projected
    // inertia is 1.25, so an initial momentum of 5 gives a case speed of 4.
    for _ in 0..8 {
        links.step(&mut world, &mut train, DT).unwrap();
        near(world.body(0).unwrap().angular_velocity, 4. * Vec3::Z);
        close(train.shafts[0].speed, 0.);
        close(train.shafts[1].speed, 2.);
        let (ta, tb, th) = links.gearbox_reactions(id).unwrap();
        close(ta + tb + th.z, 0.);
    }
}
