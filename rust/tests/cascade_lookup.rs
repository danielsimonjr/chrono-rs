//! ChCascadeDoc::GetNamedShape, GetRootShape and Dump from cascade-lookup.sh.
use chrono_rs::{math::Vec3, step};
const FILES: [&str; 3] = [
    include_str!("../../data/cascade/assembly.stp"),
    include_str!("cascade-lookup-nested.stp"),
    include_str!("../../data/cascade/IRB7600_23_500_m2000_rev1_01_decorated.stp"),
];

// The pattern list of cascade-lookup.sh, indexed by the second column.
const PATTERNS: [&str; 49] = [
    "Assem1",
    "Assem1/body1",
    "Assem1/body2",
    "Assem1/body*",
    "*/*",
    "Assem1/body#2",
    "Assem1/body?#1",
    "A*1/*2",
    "Assem1/S*/body2#1",
    "Assem1/S*#2/body2",
    "Assem1/S*#2/*",
    "Assem1/*/*",
    "*/*/body1",
    "Assem1/#",
    "Assem1/body1#0",
    "Assem1/body1#-1",
    "Assem1/body1#-2",
    "Assem1/body1/",
    "/Assem1",
    "",
    "Assem1/body1/x",
    "Assem1/body1#1/*",
    "*/body3",
    "Assem?",
    "Assem1/body2#2",
    "Assem1/*#3",
    "Assem10/Assem8",
    "Assem10/Assem4",
    "Assem10/Assem1",
    "Assem10/Assem5",
    "Assem10/Assem7",
    "Assem10/Assem6",
    "Assem10/Assem9",
    "Assem10/Assem3",
    "Assem10/Assem2",
    "Assem10/Assem8/marker#1",
    "Assem10/Assem4/marker#2",
    "Assem10/Assem1/marker#2",
    "Assem10/Assem5/marker#2",
    "Assem10/Assem7/marker#2",
    "Assem10/Assem6/marker#2",
    "Assem10/Assem4/marker#3",
    "Assem10/Assem3/marker#2",
    "Assem10/*/marker",
    "Assem10/Assem?/IRB*",
    "*/Assem1*/*-1?",
    "Assem10/*/marker#3",
    "Assem10/Assem4#1/marker#2",
    "Assem10/Assem1?",
];

// Exact name logic; placements carry the rounding of composed transforms.
const PLACEMENT: f64 = 1e-15;
// Default BRepGProp integration of the compound: OCCT's fixed Gauss rule
// differs from the exact value by up to 5e-13 relative on rotated copies.
const VOLUME: f64 = 1e-12;

#[test]
fn named_shapes_against_cascade_doc() {
    // The robot hierarchy is read without solid measures (cascade_mass.rs
    // measures them).
    let shapes = FILES.map(|f| {
        if f.len() > 1 << 20 {
            step::parse_tree(f)
        } else {
            step::parse(f)
        }
        .unwrap()
    });
    let rows = include_str!("cascade-lookup.csv").lines();
    assert_eq!(rows.clone().count(), 2 * FILES.len() * PATTERNS.len());
    for line in rows {
        let fields: Vec<_> = line.split(',').collect();
        let file = &shapes[fields[0].parse::<usize>().unwrap()];
        let pattern = PATTERNS[fields[1].parse::<usize>().unwrap()];
        let row: Vec<f64> = fields[2..].iter().map(|x| x.parse().unwrap()).collect();
        let to_root = row[0] == 1.;
        let found = step::find_named(file, pattern, to_root, true).unwrap();
        let documented = step::find_named(file, pattern, to_root, false).unwrap();
        for (&(i, quirk), &(j, frame)) in found.iter().zip(&documented) {
            assert_eq!(i, j);
            let parent = file[i]
                .parent
                .map_or(chrono_rs::math::Frame::IDENTITY, |p| file[p].frame);
            assert!(to_root || ((parent * frame).position - quirk.position).norm() < PLACEMENT);
        }
        assert_eq!(!found.is_empty(), row[1] == 1., "{pattern}");
        assert_eq!(found.len() as f64, row[14], "{pattern}");
        let volume: f64 = found.iter().map(|&(i, _)| file[i].volume).sum();
        assert!(
            volume.is_nan() || (volume - row[15]).abs() <= VOLUME * row[15],
            "{pattern} {volume} {}",
            row[15]
        );
        // The compiled C++ ignores set_location_to_root.
        let Some(&(_, frame)) = found.first() else {
            continue;
        };
        let [x, y, z, p] =
            [Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO].map(|v| frame.transform_point(v));
        for (i, col) in [x - p, y - p, z - p, p].into_iter().enumerate() {
            let expected = Vec3::new(row[2 + i], row[6 + i], row[10 + i]);
            assert!((col - expected).norm() < PLACEMENT, "{pattern} {col:?}");
        }
    }
}

#[test]
fn dump_and_roots() {
    let mut text = String::new();
    for f in FILES {
        let shapes = step::parse_tree(f).unwrap();
        text += &step::dump(&shapes).unwrap();
        let roots = [1, 2].map(|n| u8::from(step::root(&shapes, n).is_some()));
        text += &format!("roots {}{}\n", roots[0], roots[1]);
        assert_eq!(step::root(&shapes, 0), None);
    }
    assert_eq!(text, include_str!("cascade-lookup-dump.txt"));
}

#[test]
fn rejected_patterns() {
    let shapes = step::parse(FILES[0]).unwrap();
    // ChCascadeDoc copies the pattern into a 200-byte buffer.
    assert!(step::find_named(&shapes, &"*".repeat(199), true, false).is_some());
    assert!(step::find_named(&shapes, &"*".repeat(200), true, false).is_none());
    assert!(step::find_named(&shapes, "Assem1#2147483648", true, false).is_none());
    assert!(step::find_named(&shapes, "Assem1\0", true, false).is_none());
    assert_eq!(
        step::find_named(&shapes, "Assem1#2147483647", true, false),
        Some(vec![])
    );
    // ChCascadeDoc.cpp decrements INT_MIN, undefined in C++: a negative
    // copy number selects nothing, as for every other negative value.
    for quirks in [false, true] {
        assert_eq!(
            step::find_named(&shapes, "Assem1#-2147483648", true, quirks),
            Some(vec![])
        );
    }
}
