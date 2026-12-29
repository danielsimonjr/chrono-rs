//! Contacts of the band sprocket with a tread, replayed from the callback that ChSprocketBand
//! registers (src/tests/rust/track-band-sprocket.sh): 600 poses of the M113 gear and tread, plus a controlled 1 mm contact.
//! Tolerance: closed-form arithmetic on coordinates up to 3 m, so 1e-12 m for points, distances and
//! 1e-12 for normals, except that a normal is the difference of two points over their distance of 0.05 m
//! or more, which stays inside that bound.
use chrono_rs::{
    driveline::track::{BandContacts, BandFeature, BandHit, BandShoe, TrackSprocket},
    math::{Frame, Quat, Vec3},
};

fn data(path: &str) -> String {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/M113/");
    std::fs::read_to_string(format!("{root}{path}")).unwrap()
}

fn parts() -> (TrackSprocket, BandShoe) {
    (
        TrackSprocket::from_json(&data("sprocket/M113_SprocketBand_Left.json")).unwrap(),
        BandShoe::from_json(&data("track_shoe/M113_TrackShoeBandBushing.json")).unwrap(),
    )
}

fn compiled() -> BandContacts {
    let (gear, shoe) = parts();
    let mut contacts = BandContacts::new(&gear, &shoe).unwrap();
    assert!(!contacts.compiled_quirks);
    contacts.compiled_quirks = true;
    contacts
}

fn frame(r: &[f64]) -> Frame {
    Frame::new(
        Vec3::new(r[0], r[1], r[2]),
        Quat::new(r[3], r[4], r[5], r[6]),
    )
}

fn numbers(hit: &BandHit) -> [f64; 10] {
    let c = hit.contact;
    let (a, b, n) = (c.point_a, c.point_b, c.normal);
    [a.x, a.y, a.z, b.x, b.y, b.z, n.x, n.y, n.z, c.depth]
}

#[test]
fn contacts_match_the_real_callback() {
    let (gear, shoe) = parts();
    let profiles = BandContacts::new(&gear, &shoe).unwrap();
    check_table(include_str!("track-band-sprocket.csv"), &profiles, 601);
    check_table(
        include_str!("track-band-sprocket-legacy.csv"),
        &compiled(),
        600,
    );
}

fn check_table(table: &str, profiles: &BandContacts, expected: usize) {
    let rows: Vec<Vec<f64>> = table
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    let mut kinds = [0; 4];
    let mut worst = 0f64;
    let mut cases = 0;
    for r in rows.iter().filter(|r| r[0] == 0.) {
        let hits = profiles
            .contacts(frame(&r[2..9]), frame(&r[9..16]), true)
            .unwrap();
        let want: Vec<_> = rows.iter().filter(|c| c[0] == 1. && c[1] == r[1]).collect();
        assert_eq!(hits.len(), want.len(), "case {}", r[1]);
        assert_eq!(hits.len() as f64, r[16]);
        for (hit, want) in hits.iter().zip(want) {
            kinds[hit.feature as usize] += 1;
            for (a, b) in numbers(hit).iter().zip(&want[2..]) {
                worst = worst.max((a - b).abs());
                assert!((a - b).abs() <= 1e-12, "{hit:?} {want:?}");
            }
        }
        cases += 1;
    }
    eprintln!("{kinds:?} worst {worst:e}");
    assert_eq!(cases, expected);
    assert_eq!(cases + kinds.iter().sum::<usize>(), rows.len());
    // Every part of the profile takes part.
    assert!(kinds.iter().all(|&n| n > 50), "{kinds:?}");
}

// The tip of the belt tooth joins its two arcs at half the web thickness plus the tooth height
// (ChTrackShoeBand::ProfilePoints). A tread with its tip 1 mm inside the outer circle between two gear
// teeth penetrates by 1 mm. The historical callback measured from half the tread thickness, 1.612 mm lower.
#[test]
fn the_tooth_tip_starts_at_the_web() {
    let (gear, shoe) = parts();
    let mut profiles = BandContacts::new(&gear, &shoe).unwrap();
    let radius = 0.24;
    let half_pitch = std::f64::consts::PI / 17.;
    let tip = shoe.tooth_height + shoe.web_thickness / 2.;
    let direction = Vec3::new(half_pitch.cos(), 0., half_pitch.sin());
    let turn = (-direction.x).atan2(-direction.z);
    let tread = Frame::new(
        direction * (radius - 1e-3 + tip),
        Quat::from_axis_angle(Vec3::Y, turn),
    );
    // The middle of the 13 mm wide tip is nearest to the gear centre.
    let depth = |p: &BandContacts| {
        p.contacts(Frame::IDENTITY, tread, false)
            .unwrap()
            .iter()
            .find(|h| h.feature == BandFeature::Tip)
            .map(|h| h.contact.depth)
    };
    assert!((depth(&profiles).unwrap() + 1e-3).abs() < 1e-14);
    profiles.compiled_quirks = true;
    let error = (shoe.web_thickness - shoe.tread_thickness) / 2.;
    assert!((error - 1.612e-3).abs() < 1e-12);
    // The archived tip lies outside the circle: no contact.
    assert_eq!(depth(&profiles), None);
}

#[test]
fn bad_input_is_refused() {
    let (gear, shoe) = parts();
    let profiles = compiled();
    let bad = [
        Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY),
        Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        },
    ];
    for f in bad {
        assert!(profiles.contacts(f, Frame::IDENTITY, true).is_none());
        assert!(profiles.contacts(Frame::IDENTITY, f, true).is_none());
    }
    let short = BandShoe {
        tooth_arc_radius: 1e-3,
        ..shoe.clone()
    };
    assert!(BandContacts::new(&gear, &short).is_none());
    let other = data("sprocket/M113_SprocketDoublePin_Left.json");
    let other = TrackSprocket::from_json(&other).unwrap();
    assert!(BandContacts::new(&other, &shoe).is_none());
}
