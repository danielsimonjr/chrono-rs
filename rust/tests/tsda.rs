//! Translational spring-damper force laws integrated into a rigid system.
use chrono_rs::{
    math::Vec3,
    physics::{Body, Error, SpringState, System},
    tsda::{ForceLaw, Response},
};

fn law() -> ForceLaw {
    ForceLaw {
        rest_length: 1.,
        spring: Response::Curve(vec![[-0.5, -20.], [0., 0.], [0.5, 12.]]),
        damper: Response::Curve(vec![[-1., -8.], [0., 0.], [1., 10.]]),
        stops: Some([0.75, 1.5]),
        preload: 3.,
        stop_curves: None,
    }
}

fn scene(length: f64) -> System {
    let mut s = System::new(Vec3::ZERO);
    s.add_body(Body::new(4., Vec3::ZERO).unwrap());
    s.add_body(Body::new(2., length * Vec3::X).unwrap());
    s
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-8, "{a} vs {b}");
}

#[test]
fn asymmetric_curves_use_anchor_velocity_and_apply_equal_opposite_loads() {
    let mut s = scene(1.25);
    let body = s.body_mut(1).unwrap();
    body.velocity = 0.5 * Vec3::X;
    body.angular_velocity = Vec3::Z;
    let id = s.add_tsda(0, 1, Vec3::Y, Vec3::Y, law()).unwrap();
    // Spin gives -1 m/s at the anchor. The force is 3 - 6 - (-4) N.
    assert_eq!(
        s.spring_state(id),
        Some(SpringState {
            length: 1.25,
            velocity: -0.5,
            force: 1.
        })
    );
    s.step(0.125).unwrap();
    let a = s.body(0).unwrap();
    let b = s.body(1).unwrap();
    close(a.velocity.x, -0.125 / 4.);
    close(b.velocity.x, 0.5 + 0.125 / 2.);
    close(a.angular_velocity.z, 0.125);
    close(b.angular_velocity.z, 1. - 0.125);
}

#[test]
fn mixed_spring_ids_and_stop_forces_survive_checkpoint_replay() {
    let mut s = scene(0.74);
    s.add_spring(0, 1, 1., 20., 1.).unwrap();
    let id = s.add_tsda(0, 1, Vec3::ZERO, Vec3::ZERO, law()).unwrap();
    s.add_spring(1, 0, 0.5, 40., 2.).unwrap();
    assert_eq!(id, 1);
    assert_eq!(s.spring_count(), 3);
    // 10 mm beyond the bump stop adds 1000 N to the tabulated spring.
    let force = 3. + 0.26 * 40. + 1000.;
    close(s.spring_state(0).unwrap().force, 5.2);
    close(s.spring_state(id).unwrap().force, force);
    close(s.spring_state(2).unwrap().force, -9.6);
    s.body_mut(1).unwrap().apply_force(4. * Vec3::X);
    let saved = s.checkpoint().unwrap();
    let mut copy = System::from_checkpoint(&saved).unwrap();
    assert_eq!(copy.spring_count(), 3);
    assert_eq!(copy.checkpoint().unwrap(), saved);
    let dt = 0.0005;
    for step in 0..20 {
        s.step(dt).unwrap();
        copy.step(dt).unwrap();
        if step == 0 {
            close(
                copy.body(1).unwrap().velocity.x,
                dt * (force + 5.2 - 9.6 + 4.) / 2.,
            );
        }
        assert_eq!(s.spring_state(id), copy.spring_state(id));
    }
    assert_eq!(s.checkpoint().unwrap(), copy.checkpoint().unwrap());
}

#[test]
fn linear_force_law_matches_legacy_link_across_multiple_steps() {
    let mut legacy = scene(0.8);
    let mut configured = scene(0.8);
    legacy.add_spring(0, 1, 1., 250., 4.).unwrap();
    let linear = ForceLaw {
        rest_length: 1.,
        spring: Response::Linear(250.),
        damper: Response::Linear(4.),
        preload: 0.,
        stops: None,
        stop_curves: None,
    };
    configured
        .add_tsda(0, 1, Vec3::ZERO, Vec3::ZERO, linear)
        .unwrap();
    for _ in 0..100 {
        legacy.step(0.002).unwrap();
        configured.step(0.002).unwrap();
        let a = legacy.spring_state(0).unwrap();
        let b = configured.spring_state(0).unwrap();
        close(a.length, b.length);
        close(a.velocity, b.velocity);
        close(a.force, b.force);
    }
}

#[test]
fn invalid_laws_and_anchors_do_not_consume_ids_or_mutate_the_system() {
    let mut s = scene(1.);
    s.add_spring(0, 1, 1., 1., 1.).unwrap();
    let saved = s.checkpoint().unwrap();
    for invalid in [
        ForceLaw {
            preload: f64::NAN,
            ..law()
        },
        ForceLaw {
            stops: Some([2., 1.]),
            ..law()
        },
        ForceLaw {
            spring: Response::Curve(vec![[0., 0.], [0., 1.]]),
            ..law()
        },
        ForceLaw {
            damper: Response::Linear(-1.),
            ..law()
        },
        ForceLaw {
            stop_curves: Some([vec![], vec![[0., 0.]]]),
            ..law()
        },
        ForceLaw {
            stops: None,
            stop_curves: Some([vec![[0., 0.]], vec![[0., 0.]]]),
            ..law()
        },
    ] {
        assert_eq!(
            s.add_tsda(0, 1, Vec3::ZERO, Vec3::ZERO, invalid),
            Err(Error::InvalidSpring)
        );
    }
    for (b, anchor) in [
        (0, Vec3::ZERO),
        (2, Vec3::ZERO),
        (1, Vec3::new(f64::NAN, 0., 0.)),
    ] {
        assert_eq!(
            s.add_tsda(0, b, Vec3::ZERO, anchor, law()),
            Err(Error::InvalidSpring)
        );
    }
    assert_eq!(saved, s.checkpoint().unwrap());
    assert_eq!(s.add_tsda(0, 1, Vec3::ZERO, Vec3::ZERO, law()).unwrap(), 1);
}

#[test]
fn mapped_json_stops_apply_at_both_offset_anchors() {
    let law = ForceLaw::from_json(r#"{"Preload":7,"Deformation":[0,1],"Map Data":[[-1,0,0],[1,0,0]],"Minimum Length":0.4,"Maximum Length":0.6}"#).unwrap();
    for (length, force) in [
        (0.39, 1007.),
        (0.4, 7.),
        (0.5, 7.),
        (0.6, 7.),
        (0.61, -993.),
    ] {
        let mut world = scene(length);
        let id = world.add_tsda(0, 1, Vec3::Y, Vec3::Y, law.clone()).unwrap();
        close(world.spring_state(id).unwrap().force, force);
        let mut restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        close(restored.spring_state(id).unwrap().force, force);
        let dt = 0.001;
        restored.step(dt).unwrap();
        let a = restored.body(0).unwrap();
        let b = restored.body(1).unwrap();
        close(a.velocity.x, -force * dt / 4.);
        close(b.velocity.x, force * dt / 2.);
        close(a.angular_velocity.z, force * dt);
        close(b.angular_velocity.z, -force * dt);
    }
}
