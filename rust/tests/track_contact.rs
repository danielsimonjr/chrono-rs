//! The contact managers of tracked vehicles replayed from the real Chrono classes
//! (src/tests/rust/track-contact.sh):
//! * ChTrackContactManager on the M113 single-pin vehicle of M113_Vehicle_SinglePin.json,
//!   four cases of six steps with seeded contacts on the monitored parts, the monitored
//!   shoes, other shoes, road wheels and a ground; zero and positive distances, zero
//!   forces, shoe-sprocket pairs, flags added between steps, a step without contacts and
//!   a case without collection.
//! * ChTrackCollisionManager with a ChTrackCustomContact on eight tagged bodies, four
//!   sets of enabled kinds, two rounds of 40 collisions each with normals on both sides
//!   of the lateral threshold, and the loads of ApplyForces.
//!
//! Tolerance: 1e-12 relative to max(1, |value|). Chrono turns points and directions
//! with the rotation matrix of a frame, the port with its quaternion; both round
//! differently in the last bits. Counts, flags and booleans must be equal.
use chrono_rs::driveline::track::{
    custom_contact_forces, flag, Collision, MonitoredPart, ReportedContact, TrackCollisionManager,
    TrackContactManager, TrackCustomContact, TrackParts,
};
use chrono_rs::math::{Frame, Quat, Vec3};
use std::collections::BTreeMap;

const TOLERANCE: f64 = 1e-12;
const FLAGS: [u32; 13] = [
    flag::NONE,
    flag::CHASSIS,
    flag::SPROCKET_LEFT,
    flag::SPROCKET_RIGHT,
    flag::IDLER_LEFT,
    flag::IDLER_RIGHT,
    flag::WHEELS_LEFT,
    flag::WHEELS_RIGHT,
    flag::SHOES_LEFT,
    flag::SHOES_RIGHT,
    flag::ROLLERS_LEFT,
    flag::ROLLERS_RIGHT,
    flag::ALL,
];

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-contact.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn v(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

fn compare(worst: &mut f64, got: f64, expected: f64, what: &str) {
    let error = (got - expected).abs() / expected.abs().max(1.);
    *worst = worst.max(error);
    assert!(error <= TOLERANCE, "{what}: {got} vs {expected}");
}

#[test]
fn contact_manager_matches_the_real_class() {
    let rows = rows();
    let mut frames = Vec::new();
    let mut counts = (0, 0);
    for r in rows.iter().filter(|r| r[0] == 0.) {
        assert_eq!(r[1] as usize, frames.len());
        frames.push(Frame {
            position: v(&r[2..]),
            rotation: Quat::new(r[5], r[6], r[7], r[8]),
        });
    }
    if let Some(r) = rows.iter().find(|r| r[0] == 1.) {
        counts = (r[1] as usize, r[2] as usize);
    }
    let (nl, nr) = counts;
    assert_eq!(frames.len(), 5 + nl + nr + 3);
    let parts = TrackParts {
        chassis: 0,
        sprocket: [Some(1), Some(2)],
        idler: [Some(3), Some(4)],
        shoes: [(5..5 + nl).collect(), (5 + nl..5 + nl + nr).collect()],
    };
    let mut manager = TrackContactManager::new();
    let mut contacts = Vec::new();
    let (mut worst, mut steps, mut written, mut stored) = (0f64, 0, 0, 0);
    for r in &rows {
        match r[0] as u8 {
            2 => {
                manager = TrackContactManager::new();
                // The table holds the sprocket torque of the C++ code.
                manager.compiled_quirks = true;
                manager.set_track_shoe_index(0, r[2] as usize).unwrap();
                manager.set_track_shoe_index(1, r[3] as usize).unwrap();
                manager.set_contact_collection(r[4] != 0.);
            }
            3 => manager.monitor_contacts(r[3] as u32),
            4 => contacts.push(ReportedContact {
                body_a: r[4] as usize,
                body_b: r[5] as usize,
                point_a: v(&r[6..]),
                point_b: v(&r[9..]),
                plane: [v(&r[12..]), v(&r[15..]), v(&r[18..])],
                distance: r[21],
                force: v(&r[22..]),
                torque: v(&r[25..]),
            }),
            5 => {
                let time = 0.01 * r[2] + 0.1 * r[1];
                let before = manager.rows().len();
                manager
                    .process_vehicle(time, &parts, &frames, &contacts)
                    .unwrap();
                contacts.clear();
                let what = format!("case {} step {}", r[1], r[2]);
                assert_eq!(manager.flags(), r[3] as u32, "{what}");
                for (k, f) in FLAGS.iter().enumerate() {
                    assert_eq!(manager.in_contact(*f), r[4 + k] != 0., "{what} flag {f}");
                }
                for side in 0..2 {
                    let torque = manager
                        .sprocket_resistive_torque(side, frames[1 + side].position)
                        .unwrap();
                    for (k, got) in [torque.x, torque.y, torque.z].into_iter().enumerate() {
                        compare(&mut worst, got, r[17 + 3 * side + k], &what);
                    }
                }
                let lists = [
                    chrono_rs::driveline::track::MonitoredPart::Chassis,
                    chrono_rs::driveline::track::MonitoredPart::SprocketLeft,
                    chrono_rs::driveline::track::MonitoredPart::SprocketRight,
                    chrono_rs::driveline::track::MonitoredPart::IdlerLeft,
                    chrono_rs::driveline::track::MonitoredPart::IdlerRight,
                    chrono_rs::driveline::track::MonitoredPart::ShoeLeft,
                    chrono_rs::driveline::track::MonitoredPart::ShoeRight,
                ];
                for (k, part) in lists.into_iter().enumerate() {
                    assert_eq!(
                        manager.contacts(part).len(),
                        r[23 + k] as usize,
                        "{what} list {k}"
                    );
                    stored += manager.contacts(part).len();
                }
                let wrote = r[30] != 0.;
                assert_eq!(manager.rows().len(), before + usize::from(wrote), "{what}");
                if wrote {
                    let row = manager.rows().last().unwrap();
                    assert_eq!(row.len(), r.len() - 31, "{what}");
                    for (got, expected) in row.iter().zip(&r[31..]) {
                        compare(&mut worst, *got, *expected, &what);
                    }
                    written += 1;
                }
                steps += 1;
            }
            _ => {}
        }
    }
    assert_eq!(steps, 24);
    assert!(
        written >= 10 && stored >= 40,
        "{written} rows, {stored} stored contacts"
    );
    println!("track contact manager: {steps} steps, {written} rows, {stored} stored contacts, largest error {worst:e}");
}

/// The force law of the C++ custom contact of the generator.
struct Custom([bool; 3]);

impl Custom {
    fn force(c: &Collision, k: f64) -> Option<Vec3> {
        Some(
            c.normal * (-c.distance * k)
                + (c.point_b - c.point_a) * 37.
                + Vec3::new(0., 0.5 * k, 0.),
        )
    }
}

impl TrackCustomContact for Custom {
    fn overrides_idler_contact(&self) -> bool {
        self.0[0]
    }
    fn overrides_wheel_contact(&self) -> bool {
        self.0[1]
    }
    fn overrides_ground_contact(&self) -> bool {
        self.0[2]
    }
    fn idler_contact_force(&mut self, c: &Collision) -> Option<Vec3> {
        Self::force(c, 1e5)
    }
    fn wheel_contact_force(&mut self, c: &Collision) -> Option<Vec3> {
        Self::force(c, 2e5)
    }
    fn ground_contact_force(&mut self, c: &Collision) -> Option<Vec3> {
        Self::force(c, 3e5)
    }
}

#[test]
fn collision_manager_matches_the_real_class() {
    let rows = rows();
    let bodies: Vec<(u16, bool, Quat)> = rows
        .iter()
        .filter(|r| r[0] == 9.)
        .map(|r| (r[2] as u16, r[3] != 0., Quat::new(r[7], r[8], r[9], r[10])))
        .collect();
    assert_eq!(bodies.len(), 8);
    let mut loads: BTreeMap<(usize, usize), Vec<&Vec<f64>>> = BTreeMap::new();
    for r in rows.iter().filter(|r| r[0] == 8.) {
        loads
            .entry((r[1] as usize, r[2] as usize / 1000))
            .or_default()
            .push(r);
    }
    let (mut worst, mut kept, mut passed, mut checked) = (0f64, 0, 0, 0);
    for m in rows.iter().filter(|r| r[0] == 6.) {
        let case = m[1] as usize;
        let kinds = [m[2] != 0., m[3] != 0., m[4] != 0.];
        let mut custom = Custom(kinds);
        let mut manager = TrackCollisionManager::for_contact(&custom).unwrap();
        for round in 0..2 {
            manager.reset();
            for r in rows
                .iter()
                .filter(|r| r[0] == 7. && r[1] as usize == case && r[2] as usize / 40 == round)
            {
                let c = Collision {
                    body_a: r[3] as usize,
                    body_b: r[4] as usize,
                    point_a: v(&r[5..]),
                    point_b: v(&r[8..]),
                    normal: v(&r[11..]),
                    distance: r[14],
                };
                let (a, b) = (bodies[c.body_a], bodies[c.body_b]);
                let keep = manager.on_narrowphase(&c, [a.0, b.0], [a.2, b.2]);
                assert_eq!(keep, r[15] != 0., "manager {case} collision {}", r[2]);
                if keep {
                    passed += 1;
                } else {
                    kept += 1;
                }
            }
            let got = custom_contact_forces(manager.collisions(), &mut custom, |id| bodies[id].1)
                .unwrap();
            let expected = loads.remove(&(case, round)).unwrap_or_default();
            assert_eq!(got.len(), expected.len(), "manager {case} round {round}");
            for (g, e) in got.iter().zip(expected) {
                assert_eq!(g.body, e[3] as usize);
                let numbers = [
                    g.force.x, g.force.y, g.force.z, g.point.x, g.point.y, g.point.z,
                ];
                for (got, expected) in numbers.into_iter().zip(&e[4..10]) {
                    compare(&mut worst, got, *expected, "load");
                }
                checked += 1;
            }
        }
    }
    assert!(loads.is_empty());
    assert!(
        kept >= 20 && passed >= 20 && checked >= 40,
        "{kept} kept, {passed} passed, {checked} loads"
    );
    println!("track collision manager: {kept} kept, {passed} passed, {checked} loads, largest error {worst:e}");
}

#[test]
fn collision_manager_needs_an_override() {
    struct Nothing;
    impl TrackCustomContact for Nothing {}
    assert!(TrackCollisionManager::for_contact(&Nothing).is_none());
    assert!(TrackCollisionManager::new(false, false, false).is_none());
    // An override without its force method is rejected, as Chrono throws.
    struct Missing;
    impl TrackCustomContact for Missing {
        fn overrides_wheel_contact(&self) -> bool {
            true
        }
    }
    let mut manager = TrackCollisionManager::for_contact(&Missing).unwrap();
    let c = Collision {
        body_a: 0,
        body_b: 1,
        point_a: Vec3::ZERO,
        point_b: Vec3::ZERO,
        normal: Vec3::new(0., 0., 1.),
        distance: -1e-3,
    };
    use chrono_rs::driveline::track::part_tag::{SHOE, TRACK_WHEEL};
    assert!(!manager.on_narrowphase(&c, [TRACK_WHEEL, SHOE], [Quat::IDENTITY; 2]));
    assert!(custom_contact_forces(manager.collisions(), &mut Missing, |_| false).is_none());
    // A shoe as body A is stored as body B, with the normal reversed.
    assert!(!manager.on_narrowphase(&c, [SHOE, TRACK_WHEEL], [Quat::IDENTITY; 2]));
    let stored = manager.collisions()[1][1];
    assert_eq!(
        (stored.body_a, stored.body_b, stored.normal),
        (1, 0, Vec3::new(0., 0., -1.))
    );
    // A lateral normal is a guide pin contact for the container.
    let lateral = Collision {
        normal: Vec3::new(0., 0.8000001, 0.6),
        ..c
    };
    assert!(manager.on_narrowphase(&lateral, [TRACK_WHEEL, SHOE], [Quat::IDENTITY; 2]));
    manager.reset();
    assert!(manager.collisions().iter().all(|l| l.is_empty()));
}

fn rig_parts() -> (TrackParts, Vec<Frame>) {
    let parts = TrackParts {
        chassis: 0,
        sprocket: [Some(1), Some(2)],
        idler: [Some(3), Some(4)],
        shoes: [vec![5, 6], vec![7, 8]],
    };
    (parts, vec![Frame::IDENTITY; 10])
}

fn contact(a: usize, b: usize) -> ReportedContact {
    ReportedContact {
        body_a: a,
        body_b: b,
        point_a: Vec3::new(1., 2., 3.),
        point_b: Vec3::new(1., 2., 3.001),
        plane: [
            Vec3::new(0., 0., 1.),
            Vec3::new(1., 0., 0.),
            Vec3::new(0., 1., 0.),
        ],
        distance: -1e-3,
        force: Vec3::new(100., 5., 0.),
        torque: Vec3::ZERO,
    }
}

#[test]
fn rig_monitors_one_side_without_the_chassis() {
    let (parts, frames) = rig_parts();
    let mut manager = TrackContactManager::new();
    manager.monitor_contacts(flag::ALL);
    manager.set_contact_collection(true);
    let all: Vec<_> = (0..9)
        .flat_map(|b| [contact(b, 9), contact(9, b)])
        .collect();
    manager.process_rig(1, 0.5, &parts, &frames, &all).unwrap();
    assert_eq!(
        manager.flags(),
        flag::ALL & !flag::CHASSIS & !(0b1010101010)
    );
    assert!(!manager.in_contact(flag::CHASSIS));
    assert!(!manager.in_contact(flag::SPROCKET_LEFT));
    assert!(manager.in_contact(flag::SPROCKET_RIGHT));
    assert!(manager.in_contact(flag::IDLER_RIGHT));
    assert!(manager.in_contact(flag::SHOES_RIGHT));
    assert!(!manager.in_contact(flag::WHEELS_RIGHT));
    // The other side has no sprocket.
    assert!(manager.sprocket_resistive_torque(0, Vec3::ZERO).is_none());
    // Sprocket at the origin: the force (5, 0, 100) N on body B, on the sprocket as
    // body B and its opposite on the sprocket as body A.
    let torque = manager.sprocket_resistive_torque(1, Vec3::ZERO).unwrap();
    let force = Vec3::new(5., 0., 100.);
    let expected = Vec3::new(1., 2., 3.001).cross(force) - Vec3::new(1., 2., 3.).cross(force);
    assert!((torque - expected).dot(torque - expected) < 1e-20);
    // The C++ code adds both with the sign of body B.
    manager.compiled_quirks = true;
    let torque = manager.sprocket_resistive_torque(1, Vec3::ZERO).unwrap();
    let expected = Vec3::new(1., 2., 3.).cross(force) + Vec3::new(1., 2., 3.001).cross(force);
    assert!((torque - expected).dot(torque - expected) < 1e-20);
    assert_eq!(manager.rows().len(), 1);
    assert!(manager.write_contacts().unwrap().ends_with(",\n"));
}

#[test]
fn missing_shoe_and_rejections() {
    let (parts, frames) = rig_parts();
    let mut manager = TrackContactManager::new();
    manager.set_track_shoe_index(0, 99).unwrap();
    assert!(manager.set_track_shoe_index(2, 0).is_none());
    manager.monitor_contacts(flag::SHOES_LEFT | flag::SPROCKET_LEFT);
    // Contacts on the shoe-sprocket pair and on shoe 0, which is not monitored.
    let list = [contact(1, 5), contact(5, 9)];
    manager.process_vehicle(0., &parts, &frames, &list).unwrap();
    assert!(!manager.in_contact(flag::SHOES_LEFT));
    assert!(manager.in_contact(flag::SPROCKET_LEFT));
    let before = manager.clone();
    assert!(manager
        .process_vehicle(f64::NAN, &parts, &frames, &list)
        .is_none());
    assert!(manager
        .process_vehicle(0., &parts, &frames[..9], &list)
        .is_none());
    let mut bad = contact(1, 5);
    bad.force.x = f64::INFINITY;
    assert!(manager
        .process_vehicle(0., &parts, &frames, &[bad])
        .is_none());
    assert!(manager.process_rig(2, 0., &parts, &frames, &list).is_none());
    assert!(manager.set_render_forces(true, f64::NAN).is_none());
    assert_eq!(manager, before);
    // A positive distance or a zero force is not stored.
    let mut far = contact(1, 9);
    far.distance = 1e-9;
    let mut null = contact(1, 9);
    null.force = Vec3::ZERO;
    manager
        .process_vehicle(0., &parts, &frames, &[far, null])
        .unwrap();
    assert!(!manager.in_contact(flag::SPROCKET_LEFT));
    // Without collection there is no text.
    assert!(manager.write_contacts().is_none());
}

#[test]
fn parts_must_be_distinct_bodies() {
    let (mut parts, frames) = rig_parts();
    parts.idler[0] = Some(0);
    let mut manager = TrackContactManager::new();
    manager.monitor_contacts(flag::ALL);
    let before = manager.clone();
    assert!(manager
        .process_vehicle(0., &parts, &frames, &[contact(0, 9)])
        .is_none());
    assert_eq!(manager, before);
}

/// One contact on the sprocket, reported with the sprocket as body B and again with
/// the bodies swapped (the force and the torque on body B then change sign), gives
/// the same torque on the sprocket.
#[test]
fn sprocket_torque_does_not_depend_on_the_body_order() {
    let (parts, frames) = rig_parts();
    let center = Vec3::new(0.5, -0.2, 0.1);
    let mut b = contact(5, 1);
    b.torque = Vec3::new(1., -2., 3.);
    let a = ReportedContact {
        body_a: 1,
        body_b: 5,
        point_a: b.point_b,
        point_b: b.point_a,
        force: -b.force,
        torque: -b.torque,
        ..b
    };
    let torque = |c: ReportedContact, quirks: bool| {
        let mut manager = TrackContactManager::new();
        manager.compiled_quirks = quirks;
        manager.monitor_contacts(flag::SPROCKET_LEFT);
        manager.process_vehicle(0., &parts, &frames, &[c]).unwrap();
        manager.sprocket_resistive_torque(0, center).unwrap()
    };
    // Moment of the force (100, 5, 0) N in plane axes, (5, 0, 100) N in world axes,
    // at (1, 2, 3.001) m, plus the torque (1, -2, 3) N·m in plane axes, (-2, 3, 1) N·m
    // in world axes.
    let force = Vec3::new(5., 0., 100.);
    let expected = (Vec3::new(1., 2., 3.001) - center).cross(force) + Vec3::new(-2., 3., 1.);
    for got in [torque(b, false), torque(a, false), torque(b, true)] {
        assert!((got - expected).norm() < 1e-12, "{got:?} vs {expected:?}");
    }
    let quirk = torque(a, true);
    assert!((quirk + expected).norm() < 1e-12, "{quirk:?}");
}

/// `Process(ChTrackTestRig*)` on real rigs (records 10 to 14 of the table): a left
/// single-pin rig with its track, and two rigs from the right assembly files, one
/// without a track. Chrono builds every assembly of a JSON file on the left side, so
/// the side comes from the table.
#[test]
fn rig_manager_matches_the_real_class() {
    let rows = rows();
    let (mut worst, mut steps, mut written) = (0f64, 0, 0);
    for head in rows.iter().filter(|r| r[0] == 11.) {
        let case = head[1];
        let side = head[2] as usize;
        let shoes = head[4] as usize;
        let frames: Vec<Frame> = rows
            .iter()
            .filter(|r| r[0] == 10. && r[1] == case)
            .map(|r| Frame {
                position: v(&r[3..]),
                rotation: Quat::new(r[6], r[7], r[8], r[9]),
            })
            .collect();
        assert_eq!(frames.len(), 3 + shoes + 4);
        let mut parts = TrackParts {
            chassis: 0,
            ..TrackParts::default()
        };
        parts.sprocket[side] = Some(1);
        parts.idler[side] = Some(2);
        parts.shoes[side] = (3..3 + shoes).collect();
        let mut manager = TrackContactManager::new();
        manager.compiled_quirks = true;
        manager
            .set_track_shoe_index(side, head[5] as usize)
            .unwrap();
        manager.set_contact_collection(head[6] != 0.);
        let mut contacts = Vec::new();
        for r in rows.iter().filter(|r| r[1] == case && r[0] >= 12.) {
            match r[0] as u8 {
                12 => manager.monitor_contacts(r[3] as u32),
                13 => contacts.push(ReportedContact {
                    body_a: r[4] as usize,
                    body_b: r[5] as usize,
                    point_a: v(&r[6..]),
                    point_b: v(&r[9..]),
                    plane: [v(&r[12..]), v(&r[15..]), v(&r[18..])],
                    distance: r[21],
                    force: v(&r[22..]),
                    torque: v(&r[25..]),
                }),
                _ => {
                    let time = 0.01 * r[2] + 0.1 * case;
                    let before = manager.rows().len();
                    manager
                        .process_rig(side, time, &parts, &frames, &contacts)
                        .unwrap();
                    contacts.clear();
                    let what = format!("rig {case} step {}", r[2]);
                    assert_eq!(manager.flags(), r[3] as u32, "{what}");
                    for (k, f) in FLAGS.iter().enumerate() {
                        assert_eq!(manager.in_contact(*f), r[4 + k] != 0., "{what} flag {f}");
                    }
                    let torque = manager
                        .sprocket_resistive_torque(side, frames[1].position)
                        .unwrap();
                    for (k, got) in [torque.x, torque.y, torque.z].into_iter().enumerate() {
                        compare(&mut worst, got, r[17 + k], &what);
                    }
                    let lists = [
                        MonitoredPart::Chassis,
                        MonitoredPart::SprocketLeft,
                        MonitoredPart::SprocketRight,
                        MonitoredPart::IdlerLeft,
                        MonitoredPart::IdlerRight,
                        MonitoredPart::ShoeLeft,
                        MonitoredPart::ShoeRight,
                    ];
                    for (k, part) in lists.into_iter().enumerate() {
                        assert_eq!(
                            manager.contacts(part).len(),
                            r[20 + k] as usize,
                            "{what} list {k}"
                        );
                    }
                    let wrote = r[27] != 0.;
                    assert_eq!(manager.rows().len(), before + usize::from(wrote), "{what}");
                    if wrote {
                        let row = manager.rows().last().unwrap();
                        assert_eq!(row.len(), r.len() - 28, "{what}");
                        for (got, expected) in row.iter().zip(&r[28..]) {
                            compare(&mut worst, *got, *expected, &what);
                        }
                        written += 1;
                    }
                    steps += 1;
                }
            }
        }
    }
    assert_eq!(steps, 18);
    assert!(written >= 8, "{written} rows");
    println!("track rig contact manager: {steps} steps, {written} rows, largest error {worst:e}");
}
