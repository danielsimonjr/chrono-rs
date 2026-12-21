//! Independent OCCT STEPCAF and BRepGProp comparison from cascade-step.sh.
use chrono_rs::{math::Vec3, step};
const FILE: &str = include_str!("../../data/cascade/assembly.stp");

#[test]
fn before_tessellation() {
    let assembly = step::parse(FILE).unwrap();
    let paths: Vec<_> = assembly
        .iter()
        .map(|s| (s.path.as_str(), s.parent))
        .collect();
    assert_eq!(
        paths,
        [
            ("Assem1", None),
            ("Assem1/body1", Some(0)),
            ("Assem1/body2", Some(0))
        ]
    );
    let expected = include_str!("cascade-step.csv").lines();
    assert_eq!(expected.clone().count(), assembly.len());
    for (s, line) in assembly.iter().zip(expected) {
        let row: Vec<_> = line.split(',').map(|x| x.parse::<f64>().unwrap()).collect();
        let [x, y, z, p] =
            [Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO].map(|v| s.frame.transform_point(v));
        for (i, col) in [x - p, y - p, z - p, p].into_iter().enumerate() {
            assert!((col - Vec3::new(row[i], row[i + 4], row[i + 8])).norm() < 1e-14);
        }
        // Default OCCT properties (as in ChCascadeDoc), and adaptive integration.
        for i in [12, 16] {
            assert!((s.volume - row[i]).abs() < 2e-16);
            assert!((s.center - Vec3::new(row[i + 1], row[i + 2], row[i + 3])).norm() < 2e-12);
        }
    }
}

#[test]
fn repeated_nested_mappings_and_units() {
    let original = step::parse(FILE).unwrap();
    let text = FILE
        .replace("\r\n", "\n")
        .replace("#106, #107, #108", "#2000, #2001, #108")
        .replace(
            "ENDSEC;\nEND-ISO-10303-21;",
            r#"
#2000=MAPPED_ITEM('',#2002,#207);
#2001=MAPPED_ITEM('',#2002,#108);
#2002=REPRESENTATION_MAP(#207,#2003);
#2003=SHAPE_REPRESENTATION('',(#106,#107),#14);
#2004=PRODUCT('S','Sub''s; assembly','',(#202));
#2005=PRODUCT_DEFINITION_FORMATION('','',#2004);
#2006=PRODUCT_DEFINITION('','',#2005,#2);
#2007=PRODUCT_DEFINITION_SHAPE('','',#2006);
#2008=SHAPE_DEFINITION_REPRESENTATION(#2007,#2003);
ENDSEC; END-ISO-10303-21;"#,
        );
    let parts = step::parse(&text).unwrap();
    assert_eq!(parts.len(), 7);
    assert_eq!(parts[3].path, "Assem1/Sub's; assembly/body2");
    assert_eq!(parts[3].parent, Some(1));
    assert_eq!(parts[6].parent, Some(4));
    assert_eq!(parts[6].path, parts[3].path);
    assert!((parts[0].volume - 2. * original[0].volume).abs() < 1e-17);
    assert!((parts[3].center - original[2].center).norm() < 1e-15);
    let inverse = original[2].frame.inverse();
    assert!((parts[6].center - inverse.transform_point(original[2].center)).norm() < 1e-15);
    assert!(parts[6].frame.position.norm() < 1e-15);
    // Rotate the subassembly by +90 degrees about Z at a translated
    // origin. Parent and child transforms now do not commute.
    let rotated = text
        .replace(
            "MAPPED_ITEM('',#2002,#108);",
            r#"MAPPED_ITEM('',#2002,#2010);
#2010=AXIS2_PLACEMENT_3D('',#2011,#209,#2012);
#2011=CARTESIAN_POINT('',(1.,2.,3.));
#2012=DIRECTION('',(0.,1.,0.));"#,
        )
        .replace(
            "REPRESENTATION_MAP(#207,#2003)",
            "REPRESENTATION_MAP(#108,#2003)",
        );
    let nested = step::parse(&rotated).unwrap();
    let transform = |v: Vec3| Vec3::new(1. - v.y, 2. + v.x, 3. + v.z);
    assert!((nested[6].center - transform(original[2].center)).norm() < 1e-14);
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        assert!(
            (nested[6].frame.transform_point(p) - transform(original[2].frame.transform_point(p)))
                .norm()
                < 1e-14
        );
    }
    let mm = FILE.replace("SI_UNIT( $, .METRE. )", "SI_UNIT( .MILLI., .METRE. )");
    for (s, other) in step::parse(&mm).unwrap().iter().zip(original) {
        assert!((s.volume * 1e9 - other.volume).abs() < 1e-16);
        assert!((s.center * 1e3 - other.center).norm() < 1e-15);
        assert!((s.frame.position * 1e3 - other.frame.position).norm() < 1e-15);
    }
}

#[test]
fn reject_bad_structure_placements_and_brep() {
    for (from, to) in [
        ("#1 =", "#2 ="),
        ("#106, #107, #108", "#106, #108"),
        ("( #111 ), #14", "( #111, #111 ), #14"),
        ("( #111 ), #14", "( #111, #202 ), #14"),
        ("MANIFOLD_SOLID_BREP", "FACETED_BREP"),
        ("#58, #59, #60", "#58, #59, #217"),
        (
            "LENGTH_UNIT(  )NAMED_UNIT( #120 )",
            "LENGTH_UNIT(  )NAMED_UNIT( #122 )",
        ),
        ("#117 )LENGTH_UNIT", "#117 )SI_UNIT($,.METRE.)LENGTH_UNIT"),
        ("0.785398163397447", "1.0E999"),
        ("#106, #107, #108", "#106, #99999, #108"),
        ("#108, #48", "#108, #43"),
        ("#295, #296, #297", "#295, #296, #296"),
        ("#71, #63, #73", "#71, #73"),
        ("#71, #63, #73", "#71, #71, #73"),
        ("#587, .F.", "#587, .T."),
        ("TOROIDAL_SURFACE(", "B_SPLINE_SURFACE("),
        (
            "0.0320000000000000, 0.00200000000000000",
            "0.0320000000000000, 0.00300000000000000",
        ),
        (".METRE.", ".RADIAN."),
        (".RADIAN.", ".DEGREE."),
        ("CONTEXT( 3 )", "CONTEXT( 2 )"),
        ("END-ISO-10303-21;", ""),
        ("FILE_DESCRIPTION", "/* FILE_DESCRIPTION"),
    ] {
        let changed = FILE.replacen(from, to, 1);
        assert!(changed != FILE, "missing test key {from}");
        assert!(step::parse(&changed).is_none(), "{from}");
    }
    assert!(step::parse(&"x".repeat(2_097_153)).is_none());
    assert!(step::parse(&format!("{FILE}junk")).is_none());
}
