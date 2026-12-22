//! A checkpoint keeps the explicit proximity report and its broadphase history: a restored system reports the same
//! pairs, refuses the same collision filter edits and advances its report as the live one does.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
};

fn spheres() -> System {
    let mut world = System::new(Vec3::ZERO);
    for x in [0., 0.5, 3.] {
        let mut body = Body::new(1., Vec3::new(x, 0., 0.)).unwrap();
        body.radius = 0.4;
        world.add_body(body);
    }
    world
}

#[test]
fn restored_proximities_keep_their_report_and_pending_filter_edits() {
    let mut live = spheres();
    assert_eq!(live.update_proximities().unwrap(), &[(0, 1)]);
    // The reporting tree queues each filter edit of a bound body until its next update, up to 65,536 edits.
    let mut accepted = 0;
    while live.set_collision_filter(0, 1, 0xffff) {
        accepted += 1;
        assert!(accepted <= 1 << 16);
    }
    assert_eq!(accepted, 1 << 16);
    let restored = System::from_checkpoint(&live.checkpoint().unwrap()).unwrap();
    assert_eq!(restored.proximities(), live.proximities());
    for world in [live.clone(), restored.clone()] {
        let mut world = world;
        assert!(!world.set_collision_filter(0, 2, 0xffff));
        assert_eq!(world.bodies()[0].family, 1);
    }
    // Both apply the queued edits on the next update and report the same pairs.
    let (mut a, mut b) = (live, restored);
    a.body_mut(2).unwrap().position.x = 0.9;
    b.body_mut(2).unwrap().position.x = 0.9;
    assert_eq!(
        a.update_proximities().unwrap(),
        b.update_proximities().unwrap()
    );
    assert!(a.set_collision_filter(0, 2, 0xffff) && b.set_collision_filter(0, 2, 0xffff));
}
