//! Coupled rigid obstacles and peridynamic particles.
use chrono_rs::{
    math::{Quat, Vec3},
    peridynamics::{Contact, Error, Implicit, Material, Node, Obstacle, System},
    physics::Nsc,
};

const DT: f64 = 0.125;
const MATERIAL: Material = Material {
    young: 4.,
    density: 1.,
    damping: 0.,
    max_stretch: 0.5,
};

fn node(position: Vec3, velocity: Vec3) -> Node {
    Node {
        position,
        velocity,
        volume: 1.,
        fixed: false,
        boundary: false,
    }
}

fn sphere(position: Vec3, velocity: Vec3, mass: f64) -> Obstacle {
    Obstacle::Sphere {
        position,
        velocity,
        mass,
        radius: 0.75,
        spin: Vec3::ZERO,
    }
}

fn settings(friction: f64, restitution: f64) -> Contact {
    Contact {
        radius: 0.5,
        material: Nsc {
            friction,
            restitution,
            recovery: 0.,
            ..Nsc::default()
        },
    }
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-8, "{a:?} vs {b:?}");
}

#[test]
fn spinning_sphere_transfers_momentum_at_the_midpoint_of_overlapping_witnesses() {
    let mut model =
        System::new(vec![node(Vec3::ZERO, Vec3::ZERO)], MATERIAL, 1., Vec3::ZERO).unwrap();
    model.set_contact(settings(0.2, 0.), &[true]).unwrap();
    model
        .set_obstacles(vec![Obstacle::Sphere {
            position: 1.125 * Vec3::X,
            velocity: -3. * Vec3::X,
            radius: 0.75,
            mass: 2.,
            spin: 4. * Vec3::Z,
        }])
        .unwrap();
    model.step(DT, &[]).unwrap();
    let [impact] = model.impacts() else {
        panic!("expected one collision")
    };
    assert_eq!((impact.a, impact.b), (0, 1));
    near(impact.normal, Vec3::X);
    assert_eq!(impact.penetration, 0.125);
    // The left surface slides down due to spin. As in ChSolverPSOR, the
    // cone projection of ChConstraintContactNormal::Project saturates the
    // friction impulse on the cone (|t| = mu n) and lets the normal impulse
    // grow beyond the 2 N s that equalizes the normal speeds; the solve ends
    // when the closing normal residual is gone.
    let j = impact.impulse;
    assert!((j.y - 0.2 * j.x).abs() < 1e-12 && j.z == 0.);
    // The normal impulse lies between the frictionless 2 N s and the
    // fixed point of the cone complementarity, where the normal speed is mu
    // times the slip: (3 + mu 2.75) / (1.5 + mu^2 (1.5 + arm^2 / I)).
    let ccp = (3. + 0.2 * 2.75) / (1.5 + 0.04 * (1.5 + 0.6875f64.powi(2) / 0.45));
    assert!(j.x > 2. && j.x < ccp, "{j:?} {ccp}");
    // The normal speeds separate afterwards.
    assert!((-3. + j.x / 2.) - (-j.x) > 0.);
    near(model.nodes()[0].velocity, -j);
    let Obstacle::Sphere {
        position,
        velocity,
        spin,
        ..
    } = model.obstacles()[0]
    else {
        panic!()
    };
    near(velocity, -3. * Vec3::X + j / 2.);
    near(position, 1.125 * Vec3::X + velocity * DT);
    let inertia = 0.4 * 2. * 0.75 * 0.75;
    let arm = -(0.75 - 0.125 / 2.) * Vec3::X;
    near(spin, 4. * Vec3::Z + arm.cross(j) / inertia);
}

#[test]
fn rotated_box_reflects_only_the_normal_component_in_world_coordinates() {
    let rotation = Quat::from_axis_angle(Vec3::Z, 0.7);
    let origin = Vec3::new(1., -2., 3.);
    let n = rotation.rotate(Vec3::X);
    let tangent = rotation.rotate(Vec3::Y);
    let wall = Obstacle::Box {
        position: origin,
        rotation,
        lengths: Vec3::new(1., 4., 2.),
    };
    let particle = node(origin + 0.875 * n + 1.25 * tangent, -2. * n + tangent);
    let mut model = System::new(vec![particle], MATERIAL, 1., Vec3::ZERO).unwrap();
    model.set_contact(settings(0., 0.5), &[true]).unwrap();
    model.set_obstacles(vec![wall]).unwrap();
    let before = model.obstacles().to_vec();
    model.step(DT, &[]).unwrap();
    let [impact] = model.impacts() else {
        panic!("expected one wall collision")
    };
    assert_eq!((impact.a, impact.b), (0, 1));
    near(impact.normal, -n);
    near(impact.impulse, -3. * n);
    assert!((impact.penetration - 0.125).abs() < 1e-12);
    near(model.nodes()[0].velocity, n + tangent);
    assert_eq!(model.obstacles(), before);
}

#[test]
fn sphere_and_supported_node_solve_together_and_rollback_together() {
    for sweeps in [1, 100] {
        let mut support = node(Vec3::ZERO, Vec3::ZERO);
        support.fixed = true;
        let options = Implicit {
            break_stretch: 1.,
            tolerance: 1e-12,
            max_iterations: sweeps,
        };
        let mut model = System::new_implicit(
            vec![support, node(Vec3::X, Vec3::ZERO)],
            MATERIAL,
            1.,
            Vec3::ZERO,
            options,
        )
        .unwrap();
        model.set_contact(settings(0., 0.), &[false, true]).unwrap();
        model
            .set_obstacles(vec![sphere(2.25 * Vec3::X, -2. * Vec3::X, 2.)])
            .unwrap();
        let before = model.clone();
        if sweeps == 1 {
            assert_eq!(model.step(DT, &[]), Err(Error::NonConvergence));
            assert_eq!(model, before);
            continue;
        }
        model.step(DT, &[]).unwrap();
        // The unit bond has k=6E. Total free momentum is -4 and the
        // inelastic collision leaves the two masses at a common velocity.
        let speed = -4. / (3. + 24. * DT * DT);
        let [impact] = model.impacts() else {
            panic!("expected one touching pair")
        };
        assert_eq!((impact.a, impact.b), (1, 2));
        assert_eq!(impact.penetration, 0.);
        near(impact.impulse, 2. * (speed + 2.) * Vec3::X);
        near(model.nodes()[1].velocity, speed * Vec3::X);
        let Obstacle::Sphere { velocity, .. } = model.obstacles()[0] else {
            panic!()
        };
        near(velocity, speed * Vec3::X);
    }
}

#[test]
fn obstacle_pairs_respond_to_gravity_and_keep_node_offset_ids() {
    let gravity = -4. * Vec3::Z;
    let mut model =
        System::new(vec![node(10. * Vec3::X, Vec3::ZERO)], MATERIAL, 1., gravity).unwrap();
    model.set_contact(settings(0., 1.), &[false]).unwrap();
    let wall = Obstacle::Box {
        position: Vec3::ZERO,
        lengths: Vec3::new(2., 2., 1.),
        rotation: Quat::IDENTITY,
    };
    model
        .set_obstacles(vec![
            wall,
            sphere(1.25 * Vec3::Z, Vec3::ZERO, 2.),
            sphere(4. * Vec3::X, Vec3::X, 1.),
            sphere(5.5 * Vec3::X, -Vec3::X, 1.),
        ])
        .unwrap();
    model.step(DT, &[]).unwrap();
    assert_eq!(model.impacts().len(), 2);
    let wall_hit = model
        .impacts()
        .iter()
        .find(|p| (p.a, p.b) == (1, 2))
        .unwrap();
    near(wall_hit.normal, Vec3::Z);
    near(wall_hit.impulse, -2. * DT * gravity);
    let pair = model
        .impacts()
        .iter()
        .find(|p| (p.a, p.b) == (3, 4))
        .unwrap();
    near(pair.normal, Vec3::X);
    near(pair.impulse, 2. * Vec3::X);
    for (body, v) in model.obstacles()[1..].iter().zip([
        Vec3::ZERO,
        -Vec3::X + gravity * DT,
        Vec3::X + gravity * DT,
    ]) {
        let Obstacle::Sphere { velocity, .. } = body else {
            panic!()
        };
        near(*velocity, v);
    }
}

#[test]
fn setup_requires_contact_and_rejects_invalid_replacements_atomically() {
    let mut model =
        System::new(vec![node(Vec3::ZERO, Vec3::ZERO)], MATERIAL, 1., Vec3::ZERO).unwrap();
    let ball = sphere(5. * Vec3::X, Vec3::ZERO, 1.);
    assert_eq!(model.set_obstacles(vec![ball]), Err(Error::InvalidInput));
    model.set_contact(settings(0., 0.), &[true]).unwrap();
    let wall = Obstacle::Box {
        position: 10. * Vec3::X,
        lengths: Vec3::new(1., 1., 1.),
        rotation: Quat::new(2., 0., 0., 0.),
    };
    model.set_obstacles(vec![wall]).unwrap();
    let Obstacle::Box { rotation, .. } = model.obstacles()[0] else {
        panic!()
    };
    assert_eq!(rotation, Quat::IDENTITY);
    let before = model.clone();
    for bad in [
        sphere(Vec3::ZERO, Vec3::ZERO, 0.),
        sphere(Vec3::ZERO, Vec3::ZERO, f64::NAN),
        Obstacle::Box {
            position: Vec3::ZERO,
            lengths: Vec3::X,
            rotation: Quat::IDENTITY,
        },
        Obstacle::Box {
            position: Vec3::ZERO,
            lengths: Vec3::new(1., 1., 1.),
            rotation: Quat::new(0., 0., 0., 0.),
        },
    ] {
        assert_eq!(
            model.set_obstacles(vec![ball, bad]),
            Err(Error::InvalidInput)
        );
        assert_eq!(model, before);
    }
    model.step(DT, &[]).unwrap();
    assert_eq!(model.set_obstacles(vec![ball]), Err(Error::InvalidInput));
    assert_eq!(model.obstacles(), before.obstacles());
}
