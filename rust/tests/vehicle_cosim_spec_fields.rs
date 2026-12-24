//! Every number of the co-simulation specification files of
//! data/vehicle/cosim replaced, one at a time, by extreme values: each
//! reader of `rust/src/vehicle_cosim` either rejects the text or keeps only
//! finite state (no field prints as `inf` or `NaN`), and a granular bed
//! built from an accepted text has finite particle positions. JSON has no
//! NaN or infinity and the reader rejects an exponent beyond the double
//! range, so the extremes are the largest finite values of both
//! precisions, their negatives, zeros and subnormals.
use chrono_rs::vehicle_cosim::*;

const SPECS: [(&str, &str); 5] = [
    (
        "granular_omp",
        include_str!("../../data/vehicle/cosim/terrain/granular_omp.json"),
    ),
    (
        "granular_dem",
        include_str!("../../data/vehicle/cosim/terrain/granular_dem.json"),
    ),
    (
        "rigid",
        include_str!("../../data/vehicle/cosim/terrain/rigid.json"),
    ),
    (
        "scm_soft",
        include_str!("../../data/vehicle/cosim/terrain/scm_soft.json"),
    ),
    (
        "scm_hard",
        include_str!("../../data/vehicle/cosim/terrain/scm_hard.json"),
    ),
];
const TIRE: &str = include_str!("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json");
const TIRE_OBJ: &str = include_str!("../../data/vehicle/cosim/tire/tire_coarse.obj");

/// Tokens that are not JSON numbers or lie beyond the double range: always refused.
const NOT_FINITE: [&str; 5] = ["NaN", "Infinity", "-Infinity", "1e999", "-1e999"];

/// Beyond `float` (3.4e38), the double extremes, signed zeros and subnormals.
const EXTREMES: [&str; 9] = [
    "1e308",
    "-1e308",
    "1.7976931348623157e308",
    "3.5e38",
    "-3.5e38",
    "0",
    "-0.0",
    "5e-324",
    "1e-40",
];

/// The byte ranges of the numbers that are values (after `:`, `[` or `,`),
/// outside `//` comments.
fn numbers(text: &str) -> Vec<(usize, usize)> {
    let b = text.as_bytes();
    let mut out = Vec::new();
    let (mut i, mut last) = (0, b' ');
    while i < b.len() {
        match b[i] {
            b'/' if b.get(i + 1) == Some(&b'/') => {
                while i < b.len() && b[i] != b'\n' {
                    i += 1;
                }
                continue;
            }
            b'"' => {
                i += 1;
                while i < b.len() && b[i] != b'"' {
                    i += 1;
                }
                last = b'"';
            }
            c if (c == b'-' || c.is_ascii_digit()) && matches!(last, b':' | b'[' | b',') => {
                let start = i;
                while i < b.len() && matches!(b[i], b'0'..=b'9' | b'-' | b'+' | b'.' | b'e' | b'E')
                {
                    i += 1;
                }
                out.push((start, i));
                last = b'0';
                continue;
            }
            c if !c.is_ascii_whitespace() => last = c,
            _ => {}
        }
        i += 1;
    }
    out
}

fn finite_state(name: &str, value: &impl std::fmt::Debug) {
    let text = format!("{value:?}");
    assert!(
        !text.contains("inf") && !text.contains("NaN"),
        "{name}: accepted a non-finite state"
    );
}

#[test]
fn extreme_spec_numbers_are_rejected_or_kept_finite() {
    let mut tried = 0;
    let mut accepted = 0;
    let mut built = 0;
    for (name, spec) in SPECS {
        let spec = &if name.starts_with("granular") {
            let small = spec.replace("\"Length\": 8,", "\"Length\": 0.4,");
            small
                .replace("\"Width\": 3", "\"Width\": 0.2")
                .replace("\"Width\": 2", "\"Width\": 0.2")
        } else {
            spec.to_string()
        };
        let found = numbers(spec);
        assert!(found.len() >= 4, "{name}: {} numbers", found.len());
        for &(a, b) in &found {
            for x in NOT_FINITE {
                let text = format!("{}{x}{}", &spec[..a], &spec[b..]);
                let refused = match name {
                    "granular_omp" => GranularOmpTerrain::from_json(&text, false).is_err(),
                    "granular_dem" => GranularDemTerrain::from_json(&text, false).is_err(),
                    "rigid" => RigidTerrain::from_json(&text, false).is_err(),
                    _ => ScmTerrain::from_json(&text).is_err(),
                };
                assert!(refused, "{name} [{}] = {x}", &spec[a..b]);
            }
            for x in EXTREMES {
                let text = format!("{}{x}{}", &spec[..a], &spec[b..]);
                let tag = format!("{name} [{}] = {x}", &spec[a..b]);
                tried += 1;
                match name {
                    "granular_omp" => {
                        if let Ok(mut t) = GranularOmpTerrain::from_json(&text, false) {
                            accepted += 1;
                            finite_state(&tag, &t);
                            if t.construct().is_ok() {
                                built += 1;
                                finite_state(&tag, &t);
                            }
                        }
                    }
                    "granular_dem" => {
                        if let Ok(t) = GranularDemTerrain::from_json(&text, false) {
                            accepted += 1;
                            finite_state(&tag, &t);
                            if let Ok(points) = t.sample() {
                                built += 1;
                                assert!(points.iter().all(|p| p.is_finite()), "{tag}");
                            }
                        }
                    }
                    "rigid" => {
                        if let Ok(t) = RigidTerrain::from_json(&text, false) {
                            accepted += 1;
                            finite_state(&tag, &t);
                        }
                    }
                    _ => {
                        if let Ok(t) = ScmTerrain::from_json(&text) {
                            accepted += 1;
                            finite_state(&tag, &t);
                        }
                    }
                }
            }
        }
    }
    let found = numbers(TIRE);
    assert!(found.len() >= 6);
    for &(a, b) in &found {
        for x in NOT_FINITE {
            let text = format!("{}{x}{}", &TIRE[..a], &TIRE[b..]);
            assert!(RigidMeshTire::from_json(&text, TIRE_OBJ).is_none());
        }
        for x in EXTREMES {
            let text = format!("{}{x}{}", &TIRE[..a], &TIRE[b..]);
            tried += 1;
            if let Some(t) = RigidMeshTire::from_json(&text, TIRE_OBJ) {
                accepted += 1;
                finite_state(&format!("tire [{}] = {x}", &TIRE[a..b]), &t.tire);
            }
        }
    }
    println!("{tried} texts, {accepted} accepted, {built} beds built");
    assert!(accepted > 0 && accepted < tried && built > 0);
}

fn small(name: &str) -> String {
    let spec = SPECS.iter().find(|(n, _)| *n == name).unwrap().1;
    spec.replace("\"Length\": 8,", "\"Length\": 0.4,")
        .replace("\"Width\": 3", "\"Width\": 0.2")
        .replace("\"Width\": 2", "\"Width\": 0.2")
}

/// NaN and infinite values in the public fields of the granular nodes: a
/// bed is not built from them, and a built bed refuses to settle with them,
/// its system unchanged.
#[test]
fn non_finite_fields_are_refused_with_the_bed_unchanged() {
    type Set<T> = fn(&mut T, f64);
    let omp: [(&str, Set<GranularOmpTerrain>); 15] = [
        ("length", |t, x| t.length = x),
        ("width", |t, x| t.width = x),
        ("wall_thickness", |t, x| t.wall_thickness = x),
        ("radius", |t, x| t.radius = x),
        ("density", |t, x| t.density = x),
        ("envelope", |t, x| t.envelope = x),
        ("young_modulus", |t, x| t.material.young_modulus = x as f32),
        ("kn", |t, x| t.material.kn = x as f32),
        ("restitution", |t, x| {
            t.material.friction.restitution = x as f32
        }),
        ("init_depth", |t, x| t.init_depth = x),
        ("separation_factor", |t, x| t.separation_factor = x),
        ("proxy_radius", |t, x| t.proxy_radius = x),
        ("step_size", |t, x| t.step_size = x),
        ("settling_time", |t, x| t.settling_time = x),
        ("settling_energy", |t, x| t.settling_energy = Some(x)),
    ];
    let dem: [(&str, Set<GranularDemTerrain>); 12] = [
        ("length", |t, x| t.length = x),
        ("width", |t, x| t.width = x),
        ("radius", |t, x| t.radius = x),
        ("density", |t, x| t.density = x),
        ("young_modulus", |t, x| t.material.young_modulus = x as f32),
        ("gn", |t, x| t.material.gn = x as f32),
        ("restitution", |t, x| {
            t.material.friction.restitution = x as f32
        }),
        ("init_depth", |t, x| t.init_depth = x),
        ("separation_factor", |t, x| t.separation_factor = x),
        ("step_size", |t, x| t.step_size = x),
        ("settling_time", |t, x| t.settling_time = x),
        ("settling_energy", |t, x| t.settling_energy = Some(x)),
    ];
    let base = GranularOmpTerrain::from_json(&small("granular_omp"), false).unwrap();
    let mut built = base.clone();
    built.construct().unwrap();
    for (name, set) in omp {
        for x in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut t = base.clone();
            set(&mut t, x);
            assert!(
                t.construct().is_err() && t.system().is_none(),
                "omp {name} = {x}"
            );
            let mut t = built.clone();
            let before = format!("{:?}", t.system());
            set(&mut t, x);
            if t.settle().is_ok() {
                // A field read only at construction (the bed exists): the step stays finite.
                finite_state(&format!("omp {name} = {x}"), &t.system());
            } else {
                assert_eq!(format!("{:?}", t.system()), before, "omp {name} = {x}");
            }
        }
    }
    let base = GranularDemTerrain::from_json(&small("granular_dem"), false).unwrap();
    let mut built = base.clone();
    built.construct().unwrap();
    for (name, set) in dem {
        for x in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut t = base.clone();
            set(&mut t, x);
            assert!(
                t.construct().is_err() && t.dem().is_none(),
                "dem {name} = {x}"
            );
            let mut t = built.clone();
            let before = format!("{:?}", t.dem());
            set(&mut t, x);
            if t.settle().is_ok() {
                finite_state(&format!("dem {name} = {x}"), &t.dem());
            } else {
                assert_eq!(format!("{:?}", t.dem()), before, "dem {name} = {x}");
            }
        }
    }
}
