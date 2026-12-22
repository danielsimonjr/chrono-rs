//! ChElementCableANCF and ChBeamSectionCableANCF against the compiled
//! classes (`fea-cable-element.sh`). Closed-form records (mass, gravity,
//! shape functions, section frames, strains, loads and internal forces):
//! `|a - b| <= 1e-11 max|B|` over the record. The KRM matrices are forward
//! differences with step 1e-8, which multiply the 1e-16 rounding of the
//! forces by 1e8: `|a - b| <= 1e-6 max|H|`.
use chrono_rs::{
    beam::ancf::{
        cable_shape, cable_shape_derivatives, cable_shape_derivatives2, CableElement, CableSection,
    },
    math::Vec3,
};

const CLOSED: f64 = 1e-11;
const DIFFERENCE: f64 = 1e-6;

fn sections() -> [CableSection; 4] {
    [
        CableSection {
            young: 2e8,
            density: 7800.,
            ..CableSection::with_diameter(0.02)
        },
        CableSection {
            area: 3e-4,
            inertia: 1e-8,
            young: 1e9,
            density: 1500.,
            rayleigh_damping: 0.2,
            alpha: 0.05,
        },
        CableSection {
            young: 5e6,
            density: 900.,
            alpha: 1e-11,
            ..CableSection::with_diameter(0.05)
        },
        CableSection {
            alpha: -0.02,
            ..CableSection::default()
        },
    ]
}

fn block(v: &[f64]) -> [Vec3; 4] {
    std::array::from_fn(|i| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]))
}

struct Compare {
    compared: usize,
    worst: [f64; 2],
}

impl Compare {
    fn group(&mut self, label: &str, actual: &[f64], expected: &[f64], tolerance: f64) {
        self.floored(label, actual, expected, tolerance, f64::MIN_POSITIVE);
    }

    // Forces after a rigid motion, and strains and curvatures of a straight
    // cable, are rounding noise around zero; compare them against their
    // natural scales (E A, 1 and 1/L).
    fn floored(
        &mut self,
        label: &str,
        actual: &[f64],
        expected: &[f64],
        tolerance: f64,
        floor: f64,
    ) {
        assert_eq!(actual.len(), expected.len(), "{label}");
        let scale = expected.iter().fold(floor, |a, b| a.max(b.abs()));
        for (a, b) in actual.iter().zip(expected) {
            let error = (a - b).abs() / scale;
            self.compared += 1;
            let slot = usize::from(tolerance != CLOSED);
            self.worst[slot] = self.worst[slot].max(error);
            assert!(error <= tolerance, "{label}: {a} vs {b} (scale {scale})");
        }
    }
}

#[test]
fn cable_element_matches_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("fea-cable-element.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 116);
    let sections = sections();
    let mut elements: Vec<Option<CableElement>> = (0..4).map(|_| None).collect();
    let mut c = Compare {
        compared: 0,
        worst: [0.; 2],
    };
    let mut kinds = [0usize; 5];
    for row in &rows {
        let (kind, case) = (row[0] as usize, row[1] as usize);
        kinds[kind] += 1;
        if elements[case].is_none() {
            // The reference is the state-0 record of the same case.
            let reference = rows
                .iter()
                .find(|r| r[0] == 1. && r[1] as usize == case && r[2] == 0.)
                .unwrap();
            elements[case] = CableElement::new(&sections[case], block(&reference[3..15]));
        }
        let e = elements[case].as_ref().unwrap();
        match kind {
            0 => {
                assert_eq!(row.len(), 160);
                c.group("length", &[e.rest_length()], &row[2..3], CLOSED);
                c.group("density", &[e.linear_density()], &row[3..4], CLOSED);
                c.group("M", e.mass_matrix().as_flattened(), &row[4..148], CLOSED);
                let g = e.gravity_forces(Vec3::new(0.2, -9.81, 0.3)).unwrap();
                c.group("Fg", &g, &row[148..160], CLOSED);
            }
            1 => {
                assert_eq!(row.len(), 327);
                let (q, v) = (block(&row[3..15]), block(&row[15..27]));
                let f = e.internal_forces(q, v).unwrap();
                // A rigid motion leaves only rounding of terms of order E A.
                let s = &sections[case];
                c.floored("Fi", &f, &row[27..39], CLOSED, s.young * s.area);
                for (k, factors) in [[1., 0., 0.], [0.3, 0.7, 0.2]].iter().enumerate() {
                    let h = e.krm(q, v, factors[0], factors[1], factors[2]).unwrap();
                    let at = 39 + 144 * k;
                    c.group("H", h.as_flattened(), &row[at..at + 144], DIFFERENCE);
                }
            }
            2 => {
                assert_eq!(row.len(), 16);
                let state = rows
                    .iter()
                    .find(|r| r[0] == 1. && r[1] == row[1] && r[2] == row[2])
                    .unwrap();
                let (q, v) = (block(&state[3..15]), block(&state[15..27]));
                let (p, rot) = e.section_frame(row[3], q).unwrap();
                c.group("point", &[p.x, p.y, p.z], &row[4..7], CLOSED);
                c.group(
                    "rotation",
                    &[rot.w, rot.x, rot.y, rot.z],
                    &row[7..11],
                    CLOSED,
                );
                let lv = e.section_velocity(row[3], v).unwrap();
                c.group("velocity", &[lv.x, lv.y, lv.z], &row[11..14], CLOSED);
                let strain = e.section_strain(row[3], q).unwrap();
                c.floored("axial strain", &strain[..1], &row[14..15], CLOSED, 1.);
                let inverse_length = 1. / e.rest_length();
                c.floored(
                    "curvature",
                    &strain[1..],
                    &row[15..16],
                    CLOSED,
                    inverse_length,
                );
            }
            3 => {
                assert_eq!(row.len(), 32);
                let force = Vec3::new(row[3], row[4], row[5]);
                let (q, det) = e.load(row[2], force, false).unwrap();
                c.group("Qi", &q, &row[6..18], CLOSED);
                c.group("detJ", &[det], &row[18..19], CLOSED);
                let (q, det) = e.load(row[2], force, true).unwrap();
                c.group("Qv", &q, &row[19..31], CLOSED);
                c.group("detJv", &[det], &row[31..32], CLOSED);
            }
            4 => {
                assert_eq!(row.len(), 15);
                let l = e.rest_length();
                c.group("N", &cable_shape(row[2], l), &row[3..7], CLOSED);
                c.group(
                    "Nd",
                    &cable_shape_derivatives(row[2], l),
                    &row[7..11],
                    CLOSED,
                );
                c.group(
                    "Ndd",
                    &cable_shape_derivatives2(row[2], l),
                    &row[11..15],
                    CLOSED,
                );
            }
            _ => panic!("unknown record {kind}"),
        }
    }
    assert_eq!(kinds, [4, 16, 64, 16, 16]);
    assert!(!elements[0].as_ref().unwrap().uses_damping());
    assert!(elements[1].as_ref().unwrap().uses_damping());
    assert!(!elements[2].as_ref().unwrap().uses_damping());
    assert!(elements[3].as_ref().unwrap().uses_damping());
    println!(
        "cable element: {} values compared, largest scaled error {:e} (closed form), {:e} (KRM)",
        c.compared, c.worst[0], c.worst[1]
    );
}

#[test]
fn cable_element_rejects_invalid_input() {
    let r = [Vec3::ZERO, Vec3::X, Vec3::X, Vec3::X];
    let ok = CableSection::default();
    assert!(CableElement::new(&ok, r).is_some());
    for bad in [
        CableSection { area: 0., ..ok },
        CableSection { inertia: -1., ..ok },
        CableSection {
            young: f64::NAN,
            ..ok
        },
        CableSection {
            density: f64::INFINITY,
            ..ok
        },
        CableSection {
            alpha: f64::NAN,
            ..ok
        },
    ] {
        assert!(CableElement::new(&bad, r).is_none());
    }
    assert!(CableElement::new(&ok, [Vec3::ZERO, Vec3::X, Vec3::ZERO, Vec3::X]).is_none());
    let e = CableElement::new(&ok, r).unwrap();
    let nan = [Vec3::new(f64::NAN, 0., 0.), Vec3::X, Vec3::X, Vec3::X];
    assert!(e.internal_forces(nan, [Vec3::ZERO; 4]).is_none());
    assert!(e.krm(r, [Vec3::ZERO; 4], f64::NAN, 0., 0.).is_none());
    assert!(e.section_frame(1.5, r).is_none());
    assert!(e.section_strain(f64::NAN, r).is_none());
    // A zero tangent has no section frame.
    assert!(e
        .section_frame(0., [Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO])
        .is_none());
    assert!(e.load(0., Vec3::new(f64::NAN, 0., 0.), false).is_none());
    // At rest in the reference the forces vanish.
    let f = e.internal_forces(r, [Vec3::ZERO; 4]).unwrap();
    assert!(f.iter().all(|&x| x == 0.));
}
