//! Replays sph-splashsurf.csv, the text of the real ChFsiSplashsurfSPH (src/tests/rust/sph-splashsurf.sh):
//! the particle files of writeParticleFileJSON for four fluid sets (6-digit stream format with rounding
//! ties, subnormal, the largest and the smallest normal values, a signed zero, helper and ghost markers before the fluid) and
//! the splashsurf command lines of WriteReconstructedSurface (quiet and not, extra arguments).
//!
//! Tolerance, declared before the comparison: the texts are equal byte for byte.
use chrono_rs::{
    math::Vec3,
    sph::splashsurf::{particle_file_json, Splashsurf},
};
use std::collections::BTreeMap;

fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

#[derive(Default)]
struct Case {
    points: Vec<Vec3>,
    file: Option<String>,
    settings: Vec<f64>,
    args: String,
    command: Option<String>,
}

fn text(v: &[f64]) -> String {
    String::from_utf8(v.iter().map(|&b| b as u8).collect()).unwrap()
}

#[test]
fn texts_match_the_reference() {
    let mut cases: BTreeMap<usize, Case> = BTreeMap::new();
    for r in rows(include_str!("sph-splashsurf.csv")) {
        let c = cases.entry(r[1] as usize).or_default();
        match r[0] as i32 {
            1 => {}
            2 => c.points.push(vec3(&r[2..])),
            3 => c.file = Some(text(&r[2..])),
            4 => c.settings = r[2..].to_vec(),
            5 => c.args = text(&r[2..]),
            6 => c.command = Some(text(&r[2..])),
            t => panic!("unknown tag {t}"),
        }
    }
    let (mut files, mut commands) = (0, 0);
    for c in cases.values() {
        if let Some(f) = &c.file {
            assert_eq!(particle_file_json(&c.points).as_deref(), Some(f.as_str()));
            files += 1;
        }
        if let Some(cmd) = &c.command {
            let s = &c.settings;
            let sp = Splashsurf {
                radius: s[0],
                smoothing_length: s[1],
                cube_size: s[2],
                surface_threshold: s[3],
                arguments: c.args.clone(),
            };
            assert_eq!(
                sp.command("splashsurf", "fluid.json", "surface.obj", s[4] != 0.)
                    .as_deref(),
                Some(cmd.as_str())
            );
            commands += 1;
        }
    }
    assert_eq!((files, commands), (4, 3));
}

#[test]
fn rejected_inputs() {
    assert_eq!(particle_file_json(&[]), None);
    let s = Splashsurf {
        radius: f64::NAN,
        ..Splashsurf::default()
    };
    assert_eq!(s.command("splashsurf", "a", "b", false), None);
    let s = Splashsurf {
        radius: 1.,
        arguments: "x".repeat(4097),
        ..Splashsurf::default()
    };
    assert_eq!(s.command("splashsurf", "a", "b", false), None);
}
