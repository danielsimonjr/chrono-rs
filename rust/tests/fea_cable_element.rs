//! ChElementCableANCF and ChBeamSectionCableANCF against the compiled
//! classes (`fea-cable-element.sh`). Closed-form records (mass, gravity,
//! shape functions, section frames, strains, loads and internal forces):
//! `|a - b| <= 1e-11 max|B|` over the record.
//!
//! The KRM matrices are forward differences `(F0 - F1) / h` with `h = 1e-8`.
//! The two implementations round the forces differently by a few units in
//! the last place, and the quotient multiplies that by `1 / h`:
//! `|a - b| <= 4 (eps / h) max|H|` (8.9e-8; measured 9.5e-9).
//!
//! On a straight cable the curvature is rounding noise, and Chrono takes the
//! bending direction `r' x r'' / |r' x r''|` from that noise. With damping,
//! the derivative of the bending force with respect to the velocities is
//! `Rfactor alpha E I L sum w k_e k_e^T`, with `k_e` in the plane normal to
//! the tangent but in a direction that rounding decides. Each block (I, J)
//! of such a record can therefore differ by `2 B_IJ`, with
//! `B_IJ = |Rfactor alpha| E I L sum_q w_q b_I b_J` and
//! `b_I = (|Nd_I| |r''| + |r'| |Ndd_I|) / |r'|^3` at the three Gauss points
//! of the bending integral. The block times the unit tangent, from either
//! side, has no such term and keeps the step bound.
use chrono_rs::{
    beam::ancf::{
        cable_shape, cable_shape_derivatives, cable_shape_derivatives2, CableElement, CableSection,
    },
    fea::element_traits::BeamElement,
    math::Vec3,
};

const CLOSED: f64 = 1e-11;
const STEP: f64 = 1e-8;
const DIFFERENCE: f64 = 4. * f64::EPSILON / STEP;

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

    // Forward-difference matrix: entries within the step bound, or within it
    // plus 2 B_IJ for a straight damped cable, whose blocks times the
    // tangent stay within the step bound.
    fn krm(
        &mut self,
        label: &str,
        actual: &[[f64; 12]; 12],
        expected: &[f64],
        straight: Option<(Vec3, [[f64; 4]; 4])>,
    ) {
        let scale = expected
            .iter()
            .fold(f64::MIN_POSITIVE, |a, b| a.max(b.abs()));
        let step = DIFFERENCE * scale;
        let diff = |i: usize, j: usize| actual[i][j] - expected[12 * i + j];
        for i in 0..12 {
            for j in 0..12 {
                let allowance = straight.map_or(0., |(_, b)| 2. * b[i / 3][j / 3]);
                let error = diff(i, j).abs();
                self.compared += 1;
                if allowance == 0. {
                    self.worst[1] = self.worst[1].max(error / scale);
                }
                assert!(
                    error <= step + allowance,
                    "{label} ({i}, {j}): {} vs {} (bound {step:e} + {allowance:e})",
                    actual[i][j],
                    expected[12 * i + j]
                );
            }
        }
        let Some((t, _)) = straight else {
            return;
        };
        let t = [t.x, t.y, t.z];
        for bi in 0..4 {
            for bj in 0..4 {
                for c in 0..3 {
                    let right: f64 = (0..3).map(|d| diff(3 * bi + c, 3 * bj + d) * t[d]).sum();
                    let left: f64 = (0..3).map(|d| t[d] * diff(3 * bi + d, 3 * bj + c)).sum();
                    for (side, value) in [("H t", right), ("t H", left)] {
                        self.compared += 1;
                        self.worst[1] = self.worst[1].max(value.abs() / scale);
                        assert!(
                            value.abs() <= 2. * step,
                            "{label} {side} block ({bi}, {bj}) {c}: {value:e}"
                        );
                    }
                }
            }
        }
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
            self.worst[0] = self.worst[0].max(error);
            assert!(error <= tolerance, "{label}: {a} vs {b} (scale {scale})");
        }
    }
}

// Tangent and the bound B_IJ of the curvature-damping term (see the module
// comment), or None when the cable is curved somewhere.
fn straight_damping_bound(
    q: [Vec3; 4],
    l: f64,
    section: &CableSection,
    rfactor: f64,
) -> Option<(Vec3, [[f64; 4]; 4])> {
    let root = (3f64 / 5.).sqrt();
    let points = [
        (0.5 * (1. - root), 5. / 18.),
        (0.5, 8. / 18.),
        (0.5 * (1. + root), 5. / 18.),
    ];
    let mut bound = [[0.; 4]; 4];
    let mut tangent = Vec3::ZERO;
    for (x, w) in points {
        let (nd, ndd) = (
            cable_shape_derivatives(x, l),
            cable_shape_derivatives2(x, l),
        );
        let rx = (0..4).fold(Vec3::ZERO, |a, i| a + q[i] * nd[i]);
        let rxx = (0..4).fold(Vec3::ZERO, |a, i| a + q[i] * ndd[i]);
        let speed = rx.norm();
        if rx.cross(rxx).norm() / speed.powi(3) > 1e-9 / l {
            return None;
        }
        tangent = rx / speed;
        let b: [f64; 4] = std::array::from_fn(|i| {
            (nd[i].abs() * rxx.norm() + speed * ndd[i].abs()) / speed.powi(3)
        });
        let scale = (rfactor * section.alpha).abs() * section.young * section.inertia * l * w;
        for (i, row) in bound.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value += scale * b[i] * b[j];
            }
        }
    }
    Some((tangent, bound))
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
                // ChElementBeam::GetMass: length times area times density.
                c.group("mass", &[BeamElement::mass(e)], &[row[2] * row[3]], CLOSED);
                assert_eq!(BeamElement::rest_length(e), e.rest_length());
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
                    let expected = &row[at..at + 144];
                    let straight = (e.uses_damping() && factors[1] != 0.)
                        .then(|| straight_damping_bound(q, e.rest_length(), s, factors[1]))
                        .flatten();
                    c.krm(
                        &format!("H case {case} state {}", row[2]),
                        &h,
                        expected,
                        straight,
                    );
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
                // EvaluateSectionDisplacement: zero for the cable, as in C++.
                assert_eq!(e.section_displacement(row[3]), Some([Vec3::ZERO; 2]));
                assert_eq!(BeamElement::section_frame(e, row[3], q), Some((p, rot)));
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
        "cable element: {} values compared, largest scaled error {:e} (closed form), {:e} (KRM outside the bending direction)",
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
