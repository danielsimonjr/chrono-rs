//! Replay `materialPropertyCombine` and `pretty_format_bytes` of
//! `ChDemUtilities.h` against the host build of `dem-utilities.sh`.
//! Moduli agree to 1e-15 relative (the same double operations); the texts
//! must be equal.
use chrono_rs::dem::utilities::{material_property_combine, pretty_format_bytes};

// The fixture holds the text as numbers: the printed value as written, its
// number of characters and the unit code.
fn text_of(fields: &[&str]) -> String {
    assert!(fields[0].parse::<f64>().is_ok());
    let width: usize = fields[1].parse().unwrap();
    let unit = ["B", "KiB", "MiB", "GiB"][fields[2].parse::<usize>().unwrap()];
    assert_eq!(fields[0].len(), width);
    format!("{} {unit}", fields[0])
}

#[test]
fn helpers_match_the_compiled_header() {
    let text = include_str!("dem-utilities.csv");
    let (mut combined, mut formatted) = (0, 0);
    let mut largest: f64 = 0.;
    for line in text.lines() {
        let fields: Vec<&str> = line.split(',').collect();
        if fields[0] == "0" {
            let v: Vec<f64> = fields[1..].iter().map(|x| x.parse().unwrap()).collect();
            let (e, g) = material_property_combine(v[0], v[1], v[2], v[3]).unwrap();
            for (a, b) in [(e, v[4]), (g, v[5])] {
                largest = largest.max(((a - b) / b).abs());
            }
            combined += 1;
        } else {
            let bytes: u64 = fields[1].parse().unwrap();
            assert_eq!(pretty_format_bytes(bytes), text_of(&fields[2..]), "{line}");
            formatted += 1;
        }
    }
    assert!(largest <= 1e-15, "{largest:e}");
    assert_eq!((combined, formatted), (400, 57));
}

#[test]
fn invalid_moduli_have_no_combination() {
    assert_eq!(material_property_combine(0., 1., 0.3, 0.3), None);
    assert_eq!(material_property_combine(-1., 1., 0.3, 0.3), None);
    assert_eq!(material_property_combine(f64::NAN, 1., 0.3, 0.3), None);
    let (e, g) = material_property_combine(1., 1., 0., 0.).unwrap();
    assert_eq!((e, g), (0.5, 0.125));
}
