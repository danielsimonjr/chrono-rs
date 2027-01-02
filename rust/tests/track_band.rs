//! Band track parts replayed from the real Chrono classes (src/tests/rust/track-band.sh):
//! the TrackShoeBandBushing description with the tooth arcs, profile points and contact
//! boxes of ChTrackShoeBand, the ChSprocketBand::GetProfile outline and the segmented
//! track bending spring. Tolerance: 1e-13 relative to max(1, |value|); the arcs use
//! atan2 and sqrt, which different math libraries round differently in the last place.
//! The bending torque is plain arithmetic and compares to 1e-15.
use chrono_rs::{
    driveline::track::{BandShoe, BandWeb, BendingSpring, TrackSprocket},
    line_path::Piece,
};
use std::f64::consts::TAU;

const TOLERANCE: f64 = 1e-13;
const SHOE: &str =
    include_str!("../../data/vehicle/M113/track_shoe/M113_TrackShoeBandBushing.json");
const SPROCKET: &str = include_str!("../../data/vehicle/M113/sprocket/M113_SprocketBand_Left.json");

fn rows() -> Vec<Vec<f64>> {
    include_str!("track-band.csv")
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

/// Replace the number after `key`, searching from `after`.
fn replace(text: &str, after: &str, key: &str, value: impl std::fmt::Display) -> String {
    let start = text.find(after).unwrap();
    let at = start + text[start..].find(&format!("\"{key}\"")).unwrap();
    let colon = at + text[at..].find(':').unwrap() + 1;
    let begin = colon + text[colon..].find(|c: char| !c.is_whitespace()).unwrap();
    let end = begin + text[begin..].find([',', '\n', '}']).unwrap();
    format!("{}{}{}", &text[..begin], value, &text[end..])
}

fn num(v: f64) -> String {
    format!("{v:?}")
}

fn shoe_text(v: &[f64]) -> String {
    let t = replace(SHOE, "\"Tread\"", "Tooth Base Length", num(v[0]));
    let t = replace(&t, "\"Tread\"", "Tooth Tip Length", num(v[1]));
    let t = replace(&t, "\"Tread\"", "Tooth Height", num(v[2]));
    let t = replace(&t, "\"Web\"", "Thickness", num(v[3]));
    replace(&t, "\"Tread\"", "Tooth Arc Radius", num(v[4]))
}

fn sprocket_text(v: &[f64]) -> String {
    let t = replace(SPROCKET, "{", "Number Teeth", v[0] as i64);
    let t = replace(&t, "\"Profile\"", "Outer Radius", num(v[1]));
    let t = replace(&t, "\"Profile\"", "Base Width", num(v[2]));
    let t = replace(&t, "\"Profile\"", "Tip Width", num(v[3]));
    let t = replace(&t, "\"Profile\"", "Tooth Depth", num(v[4]));
    replace(&t, "\"Profile\"", "Arc Radius", num(v[5]))
}

fn near(actual: f64, expected: f64, tolerance: f64, context: &str, worst: &mut f64) {
    let error = (actual - expected).abs() / expected.abs().max(1.);
    *worst = worst.max(error);
    assert!(error <= tolerance, "{context}: {actual} vs {expected}");
}

fn flat(pieces: &[Piece]) -> Vec<f64> {
    let mut out = Vec::new();
    for p in pieces {
        match *p {
            Piece::Segment { start, end } => {
                out.extend([0., start.x, start.y, start.z, end.x, end.y, end.z, 0.])
            }
            Piece::Arc {
                origin,
                radius,
                angle1,
                angle2,
                counterclockwise,
            } => out.extend([
                1.,
                origin.position.x,
                origin.position.y,
                origin.position.z,
                radius,
                angle1,
                angle2,
                f64::from(counterclockwise),
            ]),
        }
    }
    out
}

#[test]
fn band_parts_match_the_real_classes() {
    let (mut worst, mut counts) = (0f64, [0usize; 3]);
    for r in rows() {
        let group = r[0] as usize;
        let context = format!("group {group} case {}", r[1]);
        counts[group] += 1;
        match group {
            0 => {
                let shoe = BandShoe::from_json(&shoe_text(&r[2..7])).unwrap();
                let actual = shoe.to_numbers();
                assert_eq!(actual.len(), r.len() - 7, "{context}");
                for (k, (a, e)) in actual.iter().zip(&r[7..]).enumerate() {
                    near(
                        *a,
                        *e,
                        TOLERANCE,
                        &format!("{context} number {k}"),
                        &mut worst,
                    );
                }
                // Both flanks run through their end points whatever the arc radius.
                if let Some(arcs) = shoe.tooth_arcs() {
                    for (arc, sign) in [(arcs.positive, 1.), (arcs.negative, -1.)] {
                        let base = [sign * shoe.tooth_base_length / 2., shoe.web_thickness / 2.];
                        let tip = [
                            sign * shoe.tooth_tip_length / 2.,
                            shoe.tooth_height + shoe.web_thickness / 2.,
                        ];
                        for p in [base, tip] {
                            let d = (p[0] - arc.center[0]).hypot(p[1] - arc.center[1]);
                            near(d, shoe.tooth_arc_radius, 1e-9, &context, &mut 0.);
                        }
                    }
                }
            }
            1 => {
                let sprocket = TrackSprocket::from_json(&sprocket_text(&r[2..8])).unwrap();
                let profile = sprocket.band_profile();
                assert_eq!(profile.is_some(), r[8] == 1., "{context}: profile flag");
                if let Some(pieces) = profile {
                    assert_eq!(pieces.len() as f64, r[9], "{context}");
                    assert_eq!(pieces.len(), 4 * sprocket.teeth);
                    let actual = flat(&pieces);
                    assert_eq!(actual.len(), r.len() - 10, "{context}");
                    for (k, (a, e)) in actual.iter().zip(&r[10..]).enumerate() {
                        near(
                            *a,
                            *e,
                            TOLERANCE,
                            &format!("{context} number {k}"),
                            &mut worst,
                        );
                    }
                }
            }
            _ => {
                let spring = BendingSpring {
                    stiffness: r[2],
                    damping: r[3],
                    preload: r[4],
                };
                let (angle, rate, compiled) = (r[5], r[6], r[7]);
                let torque = spring.torque(angle, rate).unwrap();
                if angle >= -std::f64::consts::PI {
                    near(torque, compiled, 1e-15, &context, &mut worst);
                } else {
                    // Historical rows: before #1038 Chrono wrapped with 2 pi - angle and then subtracted 2 pi,
                    // so the result was -angle. Chrono and this port now wrap with angle + 2 pi.
                    let wrong = r[4] - r[2] * -angle - r[3] * rate;
                    near(compiled, wrong, 1e-15, &context, &mut worst);
                    near(
                        torque,
                        r[4] - r[2] * (angle + TAU) - r[3] * rate,
                        1e-15,
                        &context,
                        &mut worst,
                    );
                    assert!(
                        (torque - compiled).abs() > 1e-6 * r[2].max(1.),
                        "{context}: no defect"
                    );
                }
            }
        }
    }
    assert_eq!(counts, [10, 8, 336]);
    println!("track band: {counts:?} rows, largest relative error {worst:.3e}");
}

#[test]
fn m113_band_shoe_values() {
    let shoe = BandShoe::from_json(SHOE).unwrap();
    assert_eq!(shoe.pitch(), 0.055016 + 0.03484);
    assert_eq!(shoe.web_segments(), 1);
    let BandWeb::Bushing { bushing, .. } = &shoe.web else {
        panic!()
    };
    assert_eq!(bushing.dof, Some([0., 0., 500., 25.]));
    let boxes = shoe.contact_boxes();
    assert_eq!(boxes[1].size.x, 0.055016);
    assert_eq!(boxes[2].center.z, (-0.019552 - 0.016328) / 2.);
    let (points, normals) = shoe.profile_points().unwrap();
    assert_eq!((points.len(), normals.len()), (9, 9));
    // The first point is the base of the -X flank and the last one the base of the +X flank.
    assert!((points[0][0] + 0.055016 / 2.).abs() < 1e-12);
    assert!((points[8][0] - 0.055016 / 2.).abs() < 1e-12);
    assert_eq!(points[4], [0., 0.04004 + 0.019552 / 2.]);
}

#[test]
fn band_shoe_rejects_bad_files() {
    let bad = |from: &str, to: &str| {
        assert!(SHOE.contains(from), "{from}");
        BandShoe::from_json(&SHOE.replacen(from, to, 1))
    };
    assert!(BandShoe::from_json("").is_none());
    assert!(bad("TrackShoeBandBushing", "TrackShoeBandANCF").is_none());
    assert!(bad("\"Belt Width\": 0.3175", "\"Belt Width\": 0").is_none());
    assert!(bad("\"Number Segments\": 1", "\"Number Segments\": 0").is_none());
    assert!(bad("\"Number Segments\": 1", "\"Number Segments\": 1.5").is_none());
    assert!(bad("\"Tooth Arc Radius\": 0.05616", "\"Tooth Arc Radius\": -1").is_none());
    assert!(bad("\"Offset\": 0", "\"Offset\": 1e999").is_none());
    assert!(bad("Bushing Data", "Bushings").is_none());
    assert!(bad("\"Stiffness Linear\": 7e7", "\"Stiffness Linear\": -1").is_none());
    assert!(bad("Tooth Material", "Teeth Material").is_none());
    assert!(bad("[ 0.0529, 0.0114, 0.075 ]", "[ 0.0529, 0, 0.075 ]").is_none());
}

#[test]
fn band_sprocket_outline_is_closed_and_rejects_bad_files() {
    let sprocket = TrackSprocket::from_json(SPROCKET).unwrap();
    assert_eq!(sprocket.teeth, 17);
    assert_eq!(sprocket.assembly_radius(), 0.24);
    let pieces = sprocket.band_profile().unwrap();
    assert_eq!(pieces.len(), 68);
    // Each tooth runs: concave arc, tip segment, concave arc, outer arc. The end of one piece is the
    // start of the next; check the tip segment against the arcs next to it.
    let point = |piece: &Piece, end: bool| -> [f64; 2] {
        match *piece {
            Piece::Segment { start, end: e } => {
                let p = if end { e } else { start };
                [p.x, p.y]
            }
            Piece::Arc {
                origin,
                radius,
                angle1,
                angle2,
                ..
            } => {
                let a = if end { angle2 } else { angle1 };
                [
                    origin.position.x + radius * a.cos(),
                    origin.position.y + radius * a.sin(),
                ]
            }
        }
    };
    for tooth in pieces.chunks(4) {
        for (a, b, from_end) in [(0, 1, true), (1, 2, true)] {
            let (p, q) = (point(&tooth[a], from_end), point(&tooth[b], false));
            // arc 1 ends on the tip upper point, the segment ends on the lower arc start.
            assert!(
                (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-9,
                "tooth joint {a}-{b}"
            );
        }
    }
    assert!(sprocket.double_pin().is_none());
    assert!(
        TrackSprocket::from_json(&SPROCKET.replacen("SprocketBand", "SprocketSinglePin", 1))
            .is_none()
    );
    for (from, to) in [
        (
            "\"Number Teeth\":                   17",
            "\"Number Teeth\":                   0",
        ),
        (
            "\"Outer Radius\":                0.24",
            "\"Outer Radius\":                0",
        ),
        (
            "\"Base Width\":                  0.055",
            "\"Base Width\":                  -0.055",
        ),
        ("Tooth Depth", "Depth"),
        (
            "\"Arc Radius\":                  0.264",
            "\"Arc Radius\":                  0",
        ),
    ] {
        assert!(SPROCKET.contains(from), "{from}");
        assert!(
            TrackSprocket::from_json(&SPROCKET.replacen(from, to, 1)).is_none(),
            "{from}"
        );
    }
    // A tooth wider than the gear has no outline.
    let wide =
        TrackSprocket::from_json(&sprocket_text(&[17., 0.24, 0.6, 0.0133, 0.0402, 0.264])).unwrap();
    assert!(wide.band_profile().is_none());
    // Teeth that overlap, and a count that no machine can hold, have no outline either.
    for (teeth, base) in [(40., 0.055), (2147483647., 0.055), (2147483647., 1e-300)] {
        let text = sprocket_text(&[teeth, 0.24, base, 0.0133, 0.0402, 0.264]);
        let sprocket = TrackSprocket::from_json(&text).unwrap();
        assert!(sprocket.band_profile().is_none(), "{teeth} {base}");
    }
}

#[test]
fn bending_spring_wraps_the_angle_as_documented() {
    let spring = BendingSpring {
        stiffness: 1000.,
        damping: 10.,
        preload: 5.,
    };
    assert_eq!(spring.torque(0.5, 0.), Some(5. - 500.));
    assert_eq!(spring.torque(1., 2.), Some(5. - 1000. - 20.));
    // Above pi the angle drops by 2 pi, below -pi it rises by 2 pi. Both agree with the angle seen the other way round.
    let a = spring.torque(4., 0.).unwrap();
    let b = spring.torque(4. - TAU, 0.).unwrap();
    assert!((a - b).abs() < 1e-9);
    let c = spring.torque(-4., 0.).unwrap();
    let d = spring.torque(-4. + TAU, 0.).unwrap();
    assert!((c - d).abs() < 1e-9);
    // Before #1038 Chrono mapped -4 rad to +4 rad, with the torque 5 - 1000 * 4.
    assert!((c - (5. - 1000. * (-4. + TAU))).abs() < 1e-9);
    assert!((c - (5. - 1000. * 4.)).abs() > 1e3);
    for bad in [
        BendingSpring {
            stiffness: -1.,
            ..spring
        },
        BendingSpring {
            damping: f64::NAN,
            ..spring
        },
        BendingSpring {
            preload: f64::INFINITY,
            ..spring
        },
    ] {
        assert_eq!(bad.torque(0., 0.), None);
    }
    assert_eq!(spring.torque(f64::NAN, 0.), None);
    assert_eq!(spring.torque(0., f64::INFINITY), None);
}

// ChTrackShoeBand::m_tooth_material (BandShoe::tooth_material): read from "Tooth Material" and
// required valid.
#[test]
fn tooth_material_is_read_and_checked() {
    let shoe = BandShoe::from_json(SHOE).unwrap();
    assert!(shoe.tooth_material.friction.is_some());
    let mut bad = shoe.clone();
    bad.tooth_material.friction = Some(-1.);
    assert!(!bad.valid());
    assert!(shoe.valid());
}
