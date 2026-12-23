//! Gear outline and geometric contacts of the double-pin sprocket, replayed from
//! Chrono's original callback. Tolerance: every value is closed-form arithmetic
//! on a handful of products and one atan2, so 1e-12 absolute (metres, radians).
use chrono_rs::{
    driveline::track::{
        DoublePinBodies, DoublePinFeature, DoublePinHit, DoublePinShoe, DoublePinSprocket,
        DoublePinTopology,
    },
    line_path::Piece,
    math::{Frame, Quat, Vec3},
};

const TOLERANCE: f64 = 1e-12;

fn frame(r: &[f64]) -> Frame {
    Frame {
        position: Vec3::new(r[0], r[1], r[2]),
        rotation: Quat::new(r[3], r[4], r[5], r[6]),
    }
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-double-sprocket.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

fn fields(hit: &DoublePinHit) -> [f64; 12] {
    let c = hit.contact;
    let (n, a, b) = (c.normal, c.point_a, c.point_b);
    [
        f64::from(hit.guide()),
        c.depth,
        n.x,
        n.y,
        n.z,
        a.x,
        a.y,
        a.z,
        b.x,
        b.y,
        b.z,
        c.effective_radius,
    ]
}

struct Case {
    gear: Frame,
    shoe: DoublePinShoe,
    bodies: DoublePinBodies,
    lateral: bool,
}

fn case(row: &[f64]) -> Case {
    let topology = if row[2] == 0. {
        DoublePinTopology::OneConnector
    } else {
        DoublePinTopology::TwoConnectors
    };
    Case {
        gear: frame(&row[4..11]),
        shoe: DoublePinShoe {
            topology,
            ..DoublePinShoe::m113().unwrap()
        },
        bodies: DoublePinBodies {
            shoe: frame(&row[11..18]),
            connector_left: frame(&row[18..25]),
            connector_right: frame(&row[25..32]),
        },
        lateral: row[3] != 0.,
    }
}

fn near(actual: f64, expected: f64, context: &str, worst: &mut f64) {
    let error = (actual - expected).abs();
    *worst = worst.max(error);
    assert!(error < TOLERANCE, "{context}: {actual} vs {expected}");
}

#[test]
fn m113_gear_outline_has_seven_pieces_per_tooth() {
    let profile = DoublePinSprocket::m113().unwrap().profile().unwrap();
    let mut worst: f64 = 0.;
    let mut count = 0;
    for r in rows().iter().filter(|r| r[0] == 2.) {
        let k = r[1] as usize;
        assert_eq!(k, count);
        count += 1;
        let at = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
        let ctx = format!("piece {k}");
        match (profile[k], r[2]) {
            (Piece::Segment { start, end }, 0.) => {
                for (a, b) in [(start, at(3)), (end, at(6))] {
                    for (x, y) in [(a.x, b.x), (a.y, b.y), (a.z, b.z)] {
                        near(x, y, &ctx, &mut worst);
                    }
                }
            }
            (
                Piece::Arc {
                    origin,
                    radius,
                    angle1,
                    angle2,
                    counterclockwise,
                },
                1.,
            ) => {
                assert_eq!(origin.rotation, Quat::IDENTITY, "{ctx}");
                for (x, y) in [
                    (origin.position.x, r[3]),
                    (origin.position.y, r[4]),
                    (origin.position.z, r[5]),
                    (radius, r[6]),
                    (angle1, r[7]),
                    (angle2, r[8]),
                ] {
                    near(x, y, &ctx, &mut worst);
                }
                assert_eq!(f64::from(counterclockwise), r[9], "{ctx}");
            }
            (piece, kind) => panic!("{ctx}: {piece:?} against kind {kind}"),
        }
    }
    assert_eq!((count, profile.len()), (70, 70));
    println!("double-pin profile: 70 pieces, largest error {worst:.3e}");
}

#[test]
fn contacts_follow_the_callback_and_the_shipped_right_arc_never_reports() {
    let sprocket = DoublePinSprocket::m113().unwrap();
    let mut worst: f64 = 0.;
    let mut features = [0usize; 6];
    let mut zero_gap_guides = 0;
    let mut lost_right_arcs = 0;
    let mut cases = [0usize; 2];
    let mut corrected_hits = Vec::new();
    for r in rows().iter().filter(|r| r[0] != 2.) {
        let c = case(r);
        let hits = sprocket
            .contacts(&c.shoe, c.gear, &c.bodies, c.lateral)
            .unwrap();
        let shipped = r[0] == 1.;
        let kept: Vec<&DoublePinHit> = hits
            .iter()
            .filter(|h| !shipped || h.feature != DoublePinFeature::ArcRight)
            .collect();
        let index = r[1] as usize;
        assert_eq!(kept.len() as f64, r[32], "variant {} case {index}", r[0]);
        assert_eq!(r.len(), 33 + 12 * kept.len());
        for (j, (hit, expected)) in kept.iter().zip(r[33..].as_chunks::<12>().0).enumerate() {
            let context = format!("variant {} case {index} hit {j}", r[0]);
            for (k, (x, y)) in fields(hit).iter().zip(expected).enumerate() {
                near(*x, *y, &format!("{context} field {k}"), &mut worst);
            }
            let contact = hit.contact;
            assert!(
                ((contact.point_b - contact.point_a) - contact.normal * contact.depth).norm()
                    < 1e-12
            );
            assert!((contact.normal.norm() - 1.).abs() < 1e-12);
            if !shipped {
                features[hit.feature as usize] += 1;
                if hit.guide() {
                    assert!(c.lateral && contact.depth <= 0.);
                    zero_gap_guides += usize::from(contact.depth == 0.);
                } else {
                    assert!(contact.depth < 0., "{context}");
                }
            }
        }
        if shipped {
            lost_right_arcs += hits
                .iter()
                .filter(|h| h.feature == DoublePinFeature::ArcRight)
                .count();
        } else {
            corrected_hits.push(hits.len());
        }
        cases[usize::from(shipped)] += 1;
    }
    println!(
        "double-pin contacts: {} cases, largest error {worst:.3e}, features {features:?}",
        cases[0]
    );
    assert_eq!(cases[0], cases[1]);
    assert_eq!(cases[0], COUNT);
    assert_eq!(features, FEATURES);
    assert_eq!(zero_gap_guides, ZERO_GAP_GUIDES);
    // Each right-arc contact the corrected callback reports is absent from the shipped one.
    assert_eq!(
        lost_right_arcs,
        features[DoublePinFeature::ArcRight as usize]
    );
    assert!(lost_right_arcs > 0);
}

const COUNT: usize = 530;
const FEATURES: [usize; 6] = [279, 278, 118, 150, 291, 117];
const ZERO_GAP_GUIDES: usize = 2;

#[test]
fn right_arc_matches_the_mirrored_left_arc_analytically() {
    let sprocket = DoublePinSprocket::m113().unwrap();
    let shoe = DoublePinShoe {
        topology: DoublePinTopology::TwoConnectors,
        ..DoublePinShoe::m113().unwrap()
    };
    let (r, w, c) = (
        sprocket.arc_radius,
        sprocket.arc_center_offset,
        sprocket.arc_center_height,
    );
    let (sb, cb) = (sprocket.tooth_angle() / 2.).sin_cos();
    let d = w - r;
    let arc_x = c * sb - d * cb - r * cb;
    let arc_z = c * cb + d * sb + r * sb;
    let rho = 0.015;
    let rdiff = r - shoe.connector_radius;
    // The first cap sits below and beside the arc centre. The left arc covers
    // 198 to 270 degrees about its centre and the right arc 270 to 342.
    for (side, theta, feature, centre_x) in [
        (-1., 240_f64, DoublePinFeature::ArcLeft, -arc_x),
        (1., 300_f64, DoublePinFeature::ArcRight, arc_x),
    ] {
        let theta = theta.to_radians();
        let direction = Vec3::new(theta.cos(), 0., theta.sin());
        let arc_centre = Vec3::new(centre_x, 0.0123, arc_z);
        let cap = arc_centre + direction * rho;
        let body = Frame::new(cap - Vec3::X * (shoe.connector_length / 2.), Quat::IDENTITY);
        let far = Frame::new(Vec3::new(5., 0., 5.), Quat::IDENTITY);
        let bodies = DoublePinBodies {
            shoe: far,
            connector_left: body,
            connector_right: far,
        };
        let gear = Frame::IDENTITY;
        let hits = sprocket.contacts(&shoe, gear, &bodies, false).unwrap();
        let mine: Vec<_> = hits.iter().filter(|h| h.feature == feature).collect();
        assert_eq!(mine.len(), 1, "side {side}: {hits:?}");
        let contact = mine[0].contact;
        let normal = -direction;
        assert!((contact.depth - (rdiff - rho)).abs() < 1e-14);
        assert!((contact.normal - normal).norm() < 1e-14);
        assert!((contact.point_a - (arc_centre - normal * r)).norm() < 1e-14);
        assert!((contact.point_b - (cap - normal * shoe.connector_radius)).norm() < 1e-14);
    }
}

#[test]
fn rejects_invalid_gears_shoes_and_poses() {
    let sprocket = DoublePinSprocket::m113().unwrap();
    let shoe = DoublePinShoe::m113().unwrap();
    let bodies = DoublePinBodies {
        shoe: Frame::IDENTITY,
        connector_left: Frame::IDENTITY,
        connector_right: Frame::IDENTITY,
    };
    assert!(sprocket
        .contacts(&shoe, Frame::IDENTITY, &bodies, true)
        .is_some());
    for bad in [
        DoublePinSprocket {
            teeth: 2,
            ..sprocket
        },
        DoublePinSprocket {
            outer_radius: f64::NAN,
            ..sprocket
        },
        DoublePinSprocket {
            arc_radius: -0.01,
            ..sprocket
        },
        DoublePinSprocket {
            arc_center_offset: sprocket.arc_radius,
            ..sprocket
        },
        DoublePinSprocket {
            backlash: -1.,
            ..sprocket
        },
    ] {
        assert!(!bad.valid() && bad.profile().is_none());
        assert!(bad
            .contacts(&shoe, Frame::IDENTITY, &bodies, true)
            .is_none());
    }
    for bad in [
        DoublePinShoe {
            connector_length: 0.,
            ..shoe
        },
        DoublePinShoe {
            connector_radius: f64::INFINITY,
            ..shoe
        },
        DoublePinShoe {
            width: -0.1,
            ..shoe
        },
    ] {
        assert!(sprocket
            .contacts(&bad, Frame::IDENTITY, &bodies, true)
            .is_none());
    }
    let nan = Frame {
        position: Vec3::X * f64::NAN,
        ..Frame::IDENTITY
    };
    let stretched = Frame {
        rotation: Quat::new(2., 0., 0., 0.),
        ..Frame::IDENTITY
    };
    for pose in [nan, stretched] {
        assert!(sprocket.contacts(&shoe, pose, &bodies, true).is_none());
        for body in [
            DoublePinBodies {
                shoe: pose,
                ..bodies
            },
            DoublePinBodies {
                connector_left: pose,
                ..bodies
            },
        ] {
            assert!(sprocket
                .contacts(&shoe, Frame::IDENTITY, &body, true)
                .is_none());
        }
        // The right connector matters only with two connectors.
        let right = DoublePinBodies {
            connector_right: pose,
            ..bodies
        };
        assert!(sprocket
            .contacts(&shoe, Frame::IDENTITY, &right, true)
            .is_some());
        let two = DoublePinShoe {
            topology: DoublePinTopology::TwoConnectors,
            ..shoe
        };
        assert!(sprocket
            .contacts(&two, Frame::IDENTITY, &right, true)
            .is_none());
    }
}
