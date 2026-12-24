//! Replay the beam section bases of src/chrono/fea against compiled Chrono:
//! ChBeamSectionShape and its variants, and the profile of ChBeamSection.
use chrono_rs::{
    fea::sections::{BeamSection, SectionShape, ShapeKind},
    math::Vec3,
};

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

// Closed-form profiles: trigonometric last bits at most.
const SHAPE_TOL: f64 = 1e-15;

fn polylines(case: usize) -> Vec<Vec<Vec3>> {
    let p = |y, z| Vec3::new(0., y, z);
    if case == 6 {
        vec![
            vec![p(0., 0.), p(0.02, 0.), p(0.02, 0.01), p(0.03, 0.03)],
            vec![p(-0.01, -0.02), p(-0.03, 0.005)],
        ]
    } else {
        vec![vec![
            p(0.01, 0.01),
            p(-0.02, 0.015),
            p(-0.025, -0.01),
            p(0.005, -0.03),
            p(0.02, -0.005),
        ]]
    }
}

fn shape(case: usize) -> SectionShape {
    let mut base = BeamSection::default();
    match case {
        0 => base.draw_shape().clone(),
        1 => SectionShape::circular(0.03, SectionShape::DEFAULT_RESOLUTION).unwrap(),
        2 => SectionShape::circular(0.025, 3).unwrap(),
        3 => SectionShape::rectangular(0.04, 0.02).unwrap(),
        4 => {
            base.set_draw_thickness(0.05, 0.01).unwrap();
            base.draw_shape().clone()
        }
        5 => {
            base.set_draw_circular_radius(0.02).unwrap();
            base.draw_shape().clone()
        }
        _ => SectionShape::polyline(&polylines(case)).unwrap(),
    }
}

#[test]
fn shapes_match_cpp() {
    let table = rows(include_str!("fea-sections-shape.csv"));
    assert_eq!(table.len(), 69);
    let mut checked = 0;
    for case in 0..8 {
        let s = shape(case);
        let mut total = 0;
        for line in 0..s.num_lines() {
            let (p, n) = (s.points(line).unwrap(), s.normals(line).unwrap());
            assert_eq!(s.num_points(line), Some(p.len()));
            for (i, (p, n)) in p.iter().zip(n).enumerate() {
                let row = &table[checked];
                assert_eq!(row[..3], [case as f64, line as f64, i as f64]);
                for (k, v) in [p.y, p.z, n.y, n.z].into_iter().enumerate() {
                    assert!(
                        (v - row[3 + k]).abs() <= SHAPE_TOL,
                        "case {case} line {line} point {i}: {v} vs {}",
                        row[3 + k]
                    );
                }
                checked += 1;
                total += 1;
            }
        }
        let row = &table[checked];
        checked += 1;
        assert_eq!(
            row[..3],
            [100. + case as f64, s.num_lines() as f64, total as f64]
        );
        if case < 6 {
            for (k, v) in s.aabb().into_iter().enumerate() {
                assert!(
                    (v - row[3 + k]).abs() <= SHAPE_TOL,
                    "aabb {case}: {v} vs {}",
                    row[3 + k]
                );
            }
        }
    }
    assert_eq!(checked, table.len());
    assert!(s_absent(&shape(3)));
}

fn s_absent(s: &SectionShape) -> bool {
    s.num_points(4).is_none() && s.points(4).is_none() && s.normals(4).is_none()
}

#[test]
fn polyline_aabb_takes_the_extremes_of_its_points() {
    // The C++ base loop has no defined result: this is its documented law.
    let s = shape(6);
    assert_eq!(s.kind(), ShapeKind::Polyline);
    assert_eq!(s.aabb(), [-0.03, 0.03, -0.02, 0.03]);
    assert_eq!(shape(7).aabb(), [-0.025, 0.02, -0.03, 0.015]);
    assert_eq!(
        SectionShape::polyline(&[]).unwrap().aabb(),
        [1e30, -1e30, 1e30, -1e30]
    );
}

#[test]
fn beam_section_setters_reject_without_change() {
    let mut base = BeamSection::default();
    assert_eq!(
        base.draw_shape().kind(),
        ShapeKind::Rectangular {
            width_y: 0.01,
            width_z: 0.01
        }
    );
    base.set_draw_shape(SectionShape::circular(0.5, 4).unwrap());
    let before = base.clone();
    assert!(base.set_draw_thickness(0.1, f64::INFINITY).is_none());
    assert!(base.set_draw_circular_radius(-0.1).is_none());
    assert_eq!(base, before);
    assert_eq!(
        base.draw_shape().kind(),
        ShapeKind::Circular {
            radius: 0.5,
            resolution: 4
        }
    );
    assert!(SectionShape::rectangular(-0.1, 0.1).is_none());
    assert!(SectionShape::circular(0.1, SectionShape::MAX_RESOLUTION).is_some());
    assert!(SectionShape::circular(0.1, SectionShape::MAX_RESOLUTION + 1).is_none());
    let line: Vec<_> = (0..SectionShape::MAX_POINTS)
        .map(|i| Vec3::new(0., i as f64, 0.))
        .collect();
    assert!(SectionShape::polyline(std::slice::from_ref(&line)).is_some());
    assert!(SectionShape::polyline(&[line, vec![Vec3::ZERO, Vec3::Y]]).is_none());
}

mod cosserat {
    use super::rows;
    use chrono_rs::{
        beam::cosserat::{Axes, Damping, Inertia, Law, PlasticState, Plasticity, Section, Simple},
        fea::sections::{CosseratSection, ShapeKind},
    };

    // Products and sums of the inputs: relative bound of a few roundings.
    const REL: f64 = 1e-14;

    fn close(a: f64, b: f64, what: &str) {
        assert!(
            (a - b).abs() <= REL * b.abs().max(1e-300) + 1e-300,
            "{what}: {a} vs {b}"
        );
    }

    fn getters(s: &Simple) -> [f64; 8] {
        [s.area, s.iyy, s.izz, s.j, s.ks_y, s.ks_z, s.young, s.shear]
    }
    fn axes_of(a: Axes) -> [f64; 6] {
        [
            a.rotation,
            a.centroid[0],
            a.centroid[1],
            a.shear_rotation,
            a.shear_center[0],
            a.shear_center[1],
        ]
    }
    fn advanced(rotation: f64, cy: f64, cz: f64, shear_rotation: f64, sy: f64, sz: f64) -> Axes {
        Axes {
            rotation,
            centroid: [cy, cz],
            shear_rotation,
            shear_center: [sy, sz],
        }
    }

    fn section(case: usize) -> (Section, Vec<f64>) {
        let none = Damping::default();
        let simple = |law: Simple, axes| Section::simple(law, axes, none).unwrap();
        match case {
            0 => {
                let law = Simple::default();
                (simple(law, Axes::default()), getters(&law).to_vec())
            }
            1 => {
                let mut law = Simple {
                    young: 2e9,
                    ..Simple::default()
                };
                law.set_shear_modulus_from_poisson(0.25).unwrap();
                law.set_as_rectangular_section(0.03, 0.02).unwrap();
                law.young = 3e9;
                (simple(law, Axes::default()), getters(&law).to_vec())
            }
            3 => {
                let mut law = Simple::default();
                (law.young, law.shear) = (2e9, 7e8);
                law.set_as_circular_section(0.04).unwrap();
                (law.ks_y, law.ks_z, law.j, law.area, law.iyy, law.izz) =
                    (0.7, 0.9, 1e-7, 1.2e-3, 2e-7, 3e-7);
                (simple(law, Axes::default()), getters(&law).to_vec())
            }
            4 => {
                let law = Simple::new(2e-7, 3e-7, 1.5e-7, 8e8, 2.1e9, 1.1e-3, 0.8, 0.85);
                (simple(law, Axes::default()), getters(&law).to_vec())
            }
            5 => {
                let s = simple(Simple::default(), Axes::default());
                let Law::Simple(law) = s.law() else { panic!() };
                let g = [getters(law).to_vec(), axes_of(s.axes()).to_vec()].concat();
                (s, g)
            }
            6 => {
                let law = Simple::new(2e-7, 3e-7, 1.5e-7, 8e8, 2.1e9, 1.1e-3, 0.8, 0.85);
                let s = simple(law, advanced(0.3, 0.01, -0.02, -0.2, 0.004, 0.006));
                let g = [getters(&law).to_vec(), axes_of(s.axes()).to_vec()].concat();
                (s, g)
            }
            7 | 8 | 10 => {
                let s = Section::default();
                let g = if case == 7 {
                    vec![]
                } else {
                    axes_of(s.axes()).to_vec()
                };
                (s, g)
            }
            9 => {
                let s = Section::principal(
                    // C++ order Ax, Txx, Byy, Bzz, Hyy, Hzz = 2e6, 1e3, 4e2, 5e2, 6e5, 7e5.
                    [2e6, 6e5, 7e5, 1e3, 4e2, 5e2],
                    advanced(0.4, 0.02, -0.01, -0.3, 0.005, 0.003),
                    none,
                )
                .unwrap();
                let g = axes_of(s.axes()).to_vec();
                (s, g)
            }
            11 => {
                let k = std::array::from_fn(|i| {
                    std::array::from_fn(|j| {
                        (if i == j { 100. + 50. * i as f64 } else { 0. })
                            + if i + j == 5 { 3. } else { 0. }
                    })
                });
                let s =
                    Section::full(k, advanced(0.2, 0.01, -0.03, 0.1, 0.002, -0.004), none).unwrap();
                let g = axes_of(s.axes()).to_vec();
                (s, g)
            }
            _ => unreachable!(),
        }
    }

    fn check_rows(
        table: &[Vec<f64>],
        case: usize,
        getters: &[f64],
        f: impl Fn([f64; 6]) -> ([f64; 6], [[f64; 6]; 6]),
    ) {
        let mine: Vec<_> = table.iter().filter(|r| r[0] == case as f64).collect();
        if !getters.is_empty() || case == 2 {
            assert_eq!(mine[0][1], -1.);
            assert_eq!(mine[0].len(), 2 + getters.len(), "case {case}");
            for (k, g) in getters.iter().enumerate() {
                close(*g, mine[0][2 + k], &format!("case {case} getter {k}"));
            }
        }
        for row in mine.iter().filter(|r| r[1] >= 0.) {
            let strain: [f64; 6] = row[2..8].try_into().unwrap();
            let (stress, k) = f(strain);
            for i in 0..6 {
                let scale = row[8..14].iter().fold(0f64, |m, x| m.max(x.abs()));
                assert!(
                    (stress[i] - row[8 + i]).abs() <= REL * scale,
                    "case {case} stress {i}: {} vs {}",
                    stress[i],
                    row[8 + i]
                );
            }
            let scale = row[14..50].iter().fold(0f64, |m, x| m.max(x.abs()));
            for (n, x) in k.into_iter().flatten().enumerate() {
                assert!(
                    (x - row[14 + n]).abs() <= REL * scale,
                    "case {case} K {n}: {x} vs {}",
                    row[14 + n]
                );
            }
        }
    }

    fn elastic(s: &Section) -> impl Fn([f64; 6]) -> ([f64; 6], [[f64; 6]; 6]) + '_ {
        move |e| {
            let r = s.evaluate(e, [0.; 6]).unwrap();
            (
                [
                    r.force.x, r.force.y, r.force.z, r.torque.x, r.torque.y, r.torque.z,
                ],
                *s.stiffness(),
            )
        }
    }

    #[test]
    fn elastic_laws_match_cpp() {
        let table = rows(include_str!("fea-sections-cosserat.csv"));
        assert_eq!(table.len(), 70);
        for case in [0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11] {
            let (s, g) = section(case);
            check_rows(&table, case, &g, elastic(&s));
        }
        // Case 2: the circular shape before the field setters of case 3.
        let mut law = Simple::default();
        (law.young, law.shear) = (2e9, 7e8);
        law.set_as_circular_section(0.04).unwrap();
        check_rows(&table, 2, &getters(&law), |_| unreachable!());
    }

    #[test]
    fn damping_laws_match_cpp() {
        let table = rows(include_str!("fea-sections-cosserat.csv"));
        let linear =
            Section::simple(Simple::default(), Axes::default(), Damping::Linear([0.; 6])).unwrap();
        let Damping::Linear(c) = linear.damping_law() else {
            panic!()
        };
        let mut law = Simple {
            young: 2e9,
            ..Simple::default()
        };
        law.set_shear_modulus_from_poisson(0.25).unwrap();
        law.set_as_rectangular_section(0.03, 0.02).unwrap();
        let rayleigh = Section::simple(law, Axes::default(), Damping::Rayleigh(0.01)).unwrap();
        let Damping::Rayleigh(beta) = rayleigh.damping_law() else {
            panic!()
        };
        for (case, s, g) in [(12, &linear, c.to_vec()), (13, &rayleigh, vec![beta])] {
            check_rows(&table, case, &g, |rate| {
                let r = s.evaluate([0.; 6], rate).unwrap();
                let (f, t) = (r.damping_force, r.damping_torque);
                ([f.x, f.y, f.z, t.x, t.y, t.z], *s.damping())
            });
        }
    }

    fn uniform(i: &Inertia) -> Vec<f64> {
        let r = i.reference();
        vec![
            i.density().unwrap(),
            i.area().unwrap(),
            i.iyy().unwrap(),
            i.izz().unwrap(),
            i.section_mass().mass_per_length,
            r[0],
            r[1],
            r[0] + r[1],
        ]
    }
    fn advanced_getters(i: &Inertia) -> Vec<f64> {
        let m = i.section_mass();
        let (r, p) = (i.reference(), i.principal());
        vec![
            m.mass_per_length,
            m.mass_center[0],
            m.mass_center[1],
            r[0],
            r[1],
            r[2],
            p[0],
            p[1],
            p[2],
        ]
    }

    #[test]
    fn inertias_match_cpp() {
        let table = rows(include_str!("fea-sections-cosserat.csv"));
        let [rho, a, iy, iz] = Inertia::UNIFORM_DEFAULT;
        let shape = |w| chrono_rs::beam::euler::Shape::Rectangular {
            width_y: w,
            width_z: 0.02,
        };
        let circle = chrono_rs::beam::euler::Shape::Circular { diameter: 0.04 };
        let mut circular = Inertia::solid(circle, 2700.).unwrap();
        circular = Inertia::uniform(
            3000.,
            circular.area().unwrap(),
            circular.iyy().unwrap(),
            circular.izz().unwrap(),
        )
        .unwrap();
        let cases = [
            (14, uniform(&Inertia::uniform(rho, a, iy, iz).unwrap())),
            (15, uniform(&Inertia::solid(shape(0.03), 7800.).unwrap())),
            (16, uniform(&circular)),
            (
                17,
                uniform(&Inertia::uniform(3000., 2e-3, 4e-7, 5e-7).unwrap()),
            ),
            (18, advanced_getters(&Inertia::default())),
            (19, advanced_getters(&Inertia::default())),
        ];
        for (case, g) in cases {
            check_rows(&table, case, &g, |_| unreachable!());
        }
        // Massref: SetInertiasPerUnitLength keeps the cached principal values
        // in the compiled class; the documented law recomputes them.
        let mut quirk = Inertia::from_principal(2., [0.01, -0.02], [1., 1., 0.]).unwrap();
        let before = quirk;
        assert!(quirk
            .set_inertias_per_unit_length([f64::NAN, 0.5, 0.], true)
            .is_none());
        assert_eq!(quirk.reference(), before.reference());
        quirk
            .set_inertias_per_unit_length([0.3, 0.5, -0.05], true)
            .unwrap();
        check_rows(&table, 20, &advanced_getters(&quirk), |_| unreachable!());
        let mut documented = before;
        documented
            .set_inertias_per_unit_length([0.3, 0.5, -0.05], false)
            .unwrap();
        let expected = Inertia::from_reference(2., [0.01, -0.02], [0.3, 0.5, -0.05]).unwrap();
        assert_eq!(documented.principal(), expected.principal());
        assert_ne!(documented.principal(), quirk.principal());
        assert_eq!(documented.reference(), quirk.reference());
        assert!(Inertia::default().density().is_none());
    }

    #[test]
    fn beam_sections_match_cpp() {
        let table = rows(include_str!("fea-sections-cosserat.csv"));
        for (case, s) in [
            (
                21,
                CosseratSection::easy_rectangular(0.03, 0.02, 2e9, 7e8, 7800.).unwrap(),
            ),
            (
                22,
                CosseratSection::easy_circular(0.04, 2e9, 7e8, 2700.).unwrap(),
            ),
        ] {
            let shape = s.base().draw_shape();
            let r = s.inertia().reference();
            let g = [
                vec![
                    s.inertia().section_mass().mass_per_length,
                    r[0],
                    r[1],
                    shape.num_lines() as f64,
                ],
                shape.aabb().to_vec(),
                vec![f64::from(u8::from(s.plasticity().is_none()))],
            ]
            .concat();
            check_rows(&table, case, &g, |e| {
                (s.stress(e, None).unwrap().0, s.stiffness(e, None).unwrap())
            });
            assert!(matches!(
                shape.kind(),
                ShapeKind::Rectangular { .. } | ShapeKind::Circular { resolution: 10, .. }
            ));
        }
        assert!(CosseratSection::easy_circular(-0.04, 2e9, 7e8, 2700.).is_none());
        assert!(CosseratSection::easy_rectangular(0.03, 0.02, 2e9, 7e8, 0.).is_none());
    }

    fn plastic_section() -> CosseratSection {
        let k = std::array::from_fn(|i| {
            std::array::from_fn(|j| if i == j { 1e5 * (1 + i) as f64 } else { 0. })
        });
        let elastic = Section::full(k, Axes::default(), Damping::default()).unwrap();
        let [rho, a, iy, iz] = Inertia::UNIFORM_DEFAULT;
        CosseratSection::new(
            Inertia::uniform(rho, a, iy, iz).unwrap(),
            elastic,
            Some(Plasticity::default()),
        )
        .unwrap()
    }

    #[test]
    fn plastic_beam_section_matches_cpp() {
        let table = rows(include_str!("fea-sections-cosserat.csv"));
        let s = plastic_section();
        assert_eq!(s.plasticity().unwrap().yield_limits, [1000.; 6]);
        let rows: Vec<_> = table.iter().filter(|r| r[0] == 23.).collect();
        assert_eq!(rows.len(), 3);
        for row in rows {
            let strain: [f64; 6] = row[2..8].try_into().unwrap();
            let (elastic, none) = s.stress(strain, None).unwrap();
            assert!(none.is_none());
            let (plastic, state) = s.stress(strain, Some(PlasticState::default())).unwrap();
            let k = s.stiffness(strain, Some(PlasticState::default())).unwrap();
            let scale = row[8..20].iter().fold(0f64, |m, x| m.max(x.abs()));
            for (i, x) in elastic.into_iter().chain(plastic).enumerate() {
                assert!(
                    (x - row[8 + i]).abs() <= REL * scale,
                    "stress {i}: {x} vs {}",
                    row[8 + i]
                );
            }
            let kscale = row[20..56].iter().fold(0f64, |m, x| m.max(x.abs()));
            for (n, x) in k.into_iter().flatten().enumerate() {
                // Forward differences of the return mapping, as in C++.
                assert!(
                    (x - row[20 + n]).abs() <= 1e-6 * kscale,
                    "K {n}: {x} vs {}",
                    row[20 + n]
                );
            }
            close(state.unwrap().accumulated_flow(), row[56], "p_strain_acc");
        }
    }

    #[test]
    fn setters_reject_without_change() {
        let mut law = Simple::default();
        let start = law;
        assert!(law.set_as_rectangular_section(0., 0.1).is_none());
        assert!(law.set_as_circular_section(f64::NAN).is_none());
        assert!(law.set_shear_modulus_from_poisson(-1.).is_none());
        assert_eq!(law, start);
        let mut s = plastic_section();
        let invalid = Plasticity {
            max_iterations: 0,
            ..Plasticity::default()
        };
        assert!(s.set_plasticity(Some(invalid)).is_none());
        assert!(s.plasticity().is_some());
        s.set_plasticity(None).unwrap();
        assert!(s.plasticity().is_none());
        let inertia = Inertia::default();
        s.set_inertia(inertia);
        assert_eq!(s.inertia().reference(), inertia.reference());
        s.set_elasticity(Section::default());
        assert_eq!(
            *s.elasticity().law(),
            Law::Matrix(Box::new(*Section::default().stiffness()))
        );
        assert!(CosseratSection::new(inertia, Section::default(), Some(invalid)).is_none());
        let mut base = s.base().clone();
        base.set_draw_thickness(0.2, 0.1).unwrap();
        *s.base_mut() = base.clone();
        assert_eq!(s.base(), &base);
    }
}
