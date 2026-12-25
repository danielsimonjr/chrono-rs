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
    // SetCircular has an empty body in C++ (ChBeamSection.h:88).
    base.set_circular(false);
    base.set_circular(true);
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
        assert_eq!(table.len(), 72);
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
                (
                    s.stress(e, None).unwrap().0,
                    s.stiffness(e, None, false).unwrap(),
                )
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
            let k = s
                .stiffness(strain, Some(PlasticState::default()), false)
                .unwrap();
            // Every row yields: both tangents are the forward differences.
            let compiled = s
                .stiffness(strain, Some(PlasticState::default()), true)
                .unwrap();
            assert_eq!(k, compiled);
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
                // Forward differences of the same return mapping as C++, with
                // the same step and order: measured error 0.
                assert!(
                    (x - row[20 + n]).abs() <= REL * kscale,
                    "K {n}: {x} vs {}",
                    row[20 + n]
                );
            }
            close(state.unwrap().accumulated_flow(), row[56], "p_strain_acc");
        }
    }

    // ChBeamSectionCosserat.h:698-700 documents the elastic matrix when no
    // return mapping is needed, and .h:782 says ComputeStressWithReturnMapping
    // returns false in the elastic regime; the lumped override returns true
    // always (ChBeamSectionCosserat.cpp:800), so the compiled tangent is a
    // forward difference even below yield. The default is the documented
    // matrix; compiled_quirks gives the compiled one.
    #[test]
    fn plastic_tangent_below_yield_is_elastic() {
        let table = rows(include_str!("fea-sections-cosserat.csv"));
        let s = plastic_section();
        let rows: Vec<_> = table.iter().filter(|r| r[0] == 24.).collect();
        assert_eq!(rows.len(), 2);
        let elastic = *s.elasticity().stiffness();
        for row in rows {
            let strain: [f64; 6] = row[2..8].try_into().unwrap();
            let fresh = Some(PlasticState::default());
            let (stress, state) = s.stress(strain, fresh).unwrap();
            assert_eq!(state, fresh, "no flow below yield");
            assert_eq!(stress[..], row[14..20]);
            assert_eq!(s.stiffness(strain, fresh, false).unwrap(), elastic);
            let compiled = s.stiffness(strain, fresh, true).unwrap();
            let kscale = row[20..56].iter().fold(0f64, |m, x| m.max(x.abs()));
            for (n, x) in compiled.into_iter().flatten().enumerate() {
                assert!(
                    (x - row[20 + n]).abs() <= REL * kscale,
                    "K {n}: {x} vs {}",
                    row[20 + n]
                );
            }
        }
        // Axial stress 999.99995 below the limit 1000: the step of 1e-6
        // crosses the limit, so the compiled K00 is about 50 against 1e5.
        let near = [0.0099999995, 0., 0., 0., 0., 0.];
        let fresh = Some(PlasticState::default());
        assert_eq!(s.stiffness(near, fresh, false).unwrap()[0][0], 1e5);
        assert!((s.stiffness(near, fresh, true).unwrap()[0][0] - 50.).abs() < 1e-6);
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

mod tapered {
    use super::rows;
    use chrono_rs::beam::timoshenko::{Element, Section};

    #[test]
    fn default_fpm_sections_match_cpp() {
        let table = rows(include_str!("fea-sections-tapered.csv"));
        assert_eq!(table.len(), 4);
        let s = Section::default();
        let d = s.damping;
        let mine = [
            s.stiffness.0.as_flattened(),
            s.mass.0.as_flattened(),
            &d.coefficients,
            &[d.alpha, d.shear_factor],
        ]
        .concat();
        assert_eq!(table[0][1..], mine[..]);
        assert_eq!(
            (s.rotation, s.centroid, s.shear_center),
            (0., [0.; 2], [0.; 2])
        );
        let element = Element::new(2.5, [Section::default(); 2], 4).unwrap();
        let [a, b] = element.sections();
        assert_eq!(a.stiffness.0, s.stiffness.0);
        assert_eq!(b.mass.0, s.mass.0);
        assert_eq!(table[3][1..], [1., 1.]);
        // The C++ default object keeps GAyy = GAzz = 0 beside its unit Klaw,
        // and ComputeAverageFPM reads those scalars for the diagonal. The
        // port keeps one law: the diagonal of Klaw, as SetStiffnessMatrixFPM
        // documents. Every other entry matches; the compiled average takes the zeros.
        let average = element.average_stiffness().unwrap();
        for (n, (x, c)) in average
            .0
            .as_flattened()
            .iter()
            .zip(&table[1][1..])
            .enumerate()
        {
            if n == 7 || n == 14 {
                assert_eq!((*x, *c), (1., 0.));
            } else {
                assert_eq!(x, c, "average {n}");
            }
        }
        let compiled = element.compiled_average_stiffness([true; 2]).unwrap();
        assert_eq!(compiled.0.as_flattened(), &table[1][1..]);
        // Ends with a law of their own have no zeros; one default end keeps a fifth of the other shear stiffness.
        assert_eq!(
            element.compiled_average_stiffness([false; 2]),
            Some(average)
        );
        let mixed = element.compiled_average_stiffness([true, false]).unwrap();
        assert_eq!(
            [mixed.0[1][1], mixed.0[2][2], mixed.0[0][0]],
            [0.2, 0.2, 1.]
        );
        let station = element.station(0.3, [0.; 12]).unwrap();
        let laws = [
            station.stiffness.0.as_flattened(),
            station.mass.0.as_flattened(),
        ]
        .concat();
        for (n, (x, c)) in laws.iter().zip(&table[2][1..]).enumerate() {
            assert!((x - c).abs() <= 1e-15, "law at 0.3, {n}: {x} vs {c}");
        }
    }
}

mod rotation_series {
    use super::rows;
    use chrono_rs::fea::rotutils::{SERIES, THRESHOLD, TRUNCATION};

    // SerCoeff, SerTrunc and SerThrsh are exact constants of the header.
    #[test]
    fn ser_coeff_ser_trunc_and_ser_thrsh_match_cpp() {
        let table = rows(include_str!("fea-sections-misc.csv"));
        assert_eq!((table[0][0], table[0].len()), (0., 67));
        assert_eq!(SERIES.as_flattened(), &table[0][1..55]);
        assert_eq!(TRUNCATION.map(|n| n as f64)[..], table[0][55..61]);
        assert_eq!(THRESHOLD[..], table[0][61..67]);
    }
}

mod gauss_point {
    use super::rows;
    use chrono_rs::{
        gauss_rule::{points, Domain, GaussPoint},
        math::Vec3,
    };

    #[test]
    fn gauss_point_coordinates_tensors_and_matr_b_match_cpp() {
        let table = rows(include_str!("fea-sections-misc.csv"));
        let c = &table[1];
        assert_eq!((c[0], c.len()), (1., 29));
        let v = |k: usize| Vec3::new(c[k], c[k + 1], c[k + 2]);
        let mut p = GaussPoint::new(3, Vec3::new(0.1, -0.2, 0.3), 0.5).unwrap();
        assert_eq!(p.number() as f64, c[1]);
        // GetLocalCoordinates, and GetCoordinates before any SetCoordinates.
        assert_eq!(p.local_coordinates(), v(2));
        assert_eq!(p.absolute_coordinates(), v(5));
        // SetCoordinates, twice.
        p.set_absolute_coordinates(Vec3::new(1.5, -2.5, 3.5))
            .unwrap();
        assert_eq!(p.absolute_coordinates(), v(8));
        p.set_absolute_coordinates(Vec3::new(4., 5., 6.)).unwrap();
        assert_eq!(p.absolute_coordinates(), v(11));
        assert_eq!(p.local_coordinates(), v(2));
        assert_eq!(p.weight(), c[14]);
        // MatrB is 1 x 1; C++ leaves its entry uninitialised, the port zero.
        assert_eq!(
            [p.matrix_b.rows() as f64, p.matrix_b.columns() as f64],
            c[15..17]
        );
        assert_eq!(p.matrix_b.values(), [0.]);
        // Strain and Stress are zero Voigt tensors.
        assert_eq!(p.strain[..], c[17..23]);
        assert_eq!(p.stress[..], c[23..29]);
    }

    #[test]
    fn gauss_point_setters_reject_without_change() {
        let nan = f64::NAN;
        assert!(GaussPoint::new(1, Vec3::new(nan, 0., 0.), 1.).is_none());
        assert!(GaussPoint::new(1, Vec3::ZERO, f64::INFINITY).is_none());
        let mut p = GaussPoint::new(2, Vec3::new(1., 2., 3.), 0.25).unwrap();
        let before = p.clone();
        assert!(p.set_absolute_coordinates(Vec3::new(0., nan, 0.)).is_none());
        assert!(p.set_local_coordinates(Vec3::new(0., 0., nan)).is_none());
        assert!(p.set_weight(nan).is_none());
        assert_eq!(p, before);
        p.set_weight(0.75).unwrap();
        p.set_local_coordinates(Vec3::new(-1., 0., 1.)).unwrap();
        assert_eq!(
            (p.weight(), p.absolute_coordinates()),
            (0.75, Vec3::new(-1., 0., 1.))
        );
    }

    // SetIntOnLine has an empty body: the line domain gives no points.
    #[test]
    fn set_int_on_line_is_empty() {
        let table = rows(include_str!("fea-sections-misc.csv"));
        assert_eq!(table[2], [2., 0., 0., 0., 0., 0.]);
        for n in 0..=4 {
            assert_eq!(points(Domain::Line, n).unwrap().len(), 0);
        }
    }
}

mod matrix_corotation {
    use super::rows;
    use chrono_rs::{
        fea::corotation::{compute_ck, compute_ck_blocks, compute_kct, compute_kct_blocks, Block},
        matrix::{DenseMatrix, StorageOrder},
    };

    fn dense(r: usize, c: usize, v: &[f64]) -> DenseMatrix {
        DenseMatrix::new(r, c, v.to_vec(), StorageOrder::RowMajor).unwrap()
    }

    fn block(v: &[f64]) -> Block {
        [[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]]
    }

    // ComputeCK and ComputeKCt, both overloads, against compiled Chrono.
    #[test]
    fn compute_ck_and_compute_kct_match_cpp() {
        let table = rows(include_str!("fea-sections-misc.csv"));
        let k = dense(7, 5, &table[3][1..]);
        let kt = k.clone().into_storage(StorageOrder::ColumnMajor);
        let kt = dense(5, 7, &kt);
        let (r1, r2) = (block(&table[4][1..10]), block(&table[4][10..19]));
        let pairs = [
            (compute_ck(&k, &r1, 2).unwrap(), 5),
            (compute_kct(&kt, &r1, 2).unwrap(), 6),
            (compute_ck_blocks(&k, &[r1, r2], 2).unwrap(), 7),
            (compute_kct_blocks(&kt, &[r1, r2], 2).unwrap(), 8),
        ];
        for (m, tag) in pairs {
            assert_eq!(table[tag][0], tag as f64);
            for (n, (x, c)) in m.values().iter().zip(&table[tag][1..]).enumerate() {
                assert!((x - c).abs() <= 1e-15, "tag {tag}, entry {n}: {x} vs {c}");
            }
        }
        // The seventh row (C K) and column (K C^T) are outside both blocks.
        assert_eq!(table[5][31..36], [0.; 5]);
        assert!((0..5).all(|i| table[6][1 + 7 * i + 6] == 0.));
    }

    // One call holds K, its copy and the result: at most 2^18 entries each
    // (2 MiB), the limit of createMatrixCorotation.
    #[test]
    fn corotation_bounds_the_matrix_size() {
        use chrono_rs::fea::corotation::MAX_ENTRIES;
        let r = block(&[1., 0., 0., 0., 1., 0., 0., 0., 1.]);
        assert_eq!(MAX_ENTRIES, 1 << 18);
        let largest = dense(512, 512, &vec![0.5; MAX_ENTRIES]);
        assert_eq!(compute_ck(&largest, &r, 1).unwrap().values()[0], 0.5);
        assert!(compute_kct_blocks(&largest, &[r; 2], 2).is_some());
        assert_eq!(MAX_ENTRIES, chrono_rs::matrix::MAX_ELEMENTS);
        let above = DenseMatrix::new(513, 512, vec![0.5; 513 * 512], StorageOrder::RowMajor);
        assert!(above.is_none());
        // More rotations than MAX_SIZE / 3 blocks can use.
        let k = dense(3, 3, &[1.; 9]);
        assert!(compute_ck_blocks(&k, &vec![r; 1024], 1).is_some());
        assert!(compute_ck_blocks(&k, &vec![r; 1025], 1).is_none());
    }

    #[test]
    fn corotation_rejects_bad_blocks() {
        let k = dense(7, 5, &[1.; 35]);
        let r = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let bad = [[f64::NAN, 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        assert!(compute_ck(&k, &r, 3).is_none());
        assert!(compute_kct(&k, &r, 2).is_none());
        assert!(compute_ck(&k, &bad, 1).is_none());
        assert!(compute_ck_blocks(&k, &[r], 2).is_none());
        assert!(compute_kct_blocks(&k, &[r, bad], 1).is_none());
        assert_eq!(compute_ck(&k, &r, 0).unwrap().values(), [0.; 35]);
        assert_eq!(compute_ck(&k, &r, 2).unwrap().values()[..30], [1.; 30]);
    }
}

mod element_interfaces {
    use super::rows;
    use chrono_rs::{
        fea::element_traits::{CorotationalElement, TetrahedronElement},
        hexa,
        math::Vec3,
        tetra10,
    };

    // The stretch, shear and rotation R1 of the generator.
    fn moved(r: &[f64], p: Vec3) -> Vec3 {
        let q = [1.1 * p.x + 0.05 * p.y, 0.95 * p.y, p.z + 0.02 * p.x];
        let row = |i: usize| r[3 * i] * q[0] + r[3 * i + 1] * q[1] + r[3 * i + 2] * q[2];
        Vec3::new(row(0), row(1), row(2))
    }

    fn close(a: &[f64], b: &[f64], what: &str) {
        assert_eq!(a.len(), b.len());
        for (n, (x, c)) in a.iter().zip(b).enumerate() {
            assert!((x - c).abs() <= 1e-14, "{what} {n}: {x} vs {c}");
        }
    }

    fn tetra_reference() -> [Vec3; 10] {
        let p = Vec3::new;
        [
            p(0., 0., 0.),
            p(1., 0., 0.),
            p(0., 1., 0.),
            p(0., 0., 1.),
            p(0.5, 0., 0.),
            p(0.5, 0.5, 0.),
            p(0., 0.5, 0.),
            p(0., 0., 0.5),
            p(0.5, 0., 0.5),
            p(0., 0.5, 0.5),
        ]
    }

    // GetTetrahedronNode and UpdateRotation of ChElementTetraCorot_10, and
    // UpdateRotation of ChElementHexaCorot_8, against compiled Chrono.
    #[test]
    fn tetrahedron_node_and_update_rotation_match_cpp() {
        let table = rows(include_str!("fea-sections-misc.csv"));
        let r1 = &table[4][1..10];
        let material = tetra10::Material {
            young: 2e9,
            poisson: 0.3,
            density: 1000.,
            rayleigh_alpha: 0.,
            rayleigh_beta: 0.,
        };
        let reference = tetra_reference();
        let tetra = tetra10::Corotational::new(reference, material, false).unwrap();
        assert_eq!(table[9][0], 9.);
        for n in 0..4 {
            let x = tetra.tetrahedron_node(n).unwrap();
            assert_eq!([x.x, x.y, x.z], table[9][1 + 3 * n..4 + 3 * n]);
        }
        assert_eq!(tetra.tetrahedron_node(4), None);
        let positions: Vec<Vec3> = reference.iter().map(|&p| moved(r1, p)).collect();
        let a = tetra.update_rotation(&positions).unwrap();
        close(a.as_flattened(), &table[9][13..22], "tetra10 rotation");
        assert!(tetra.update_rotation(&positions[..9]).is_none());
        // The mesh element names its corner nodes by index.
        let element = tetra10::Element {
            nodes: [9, 8, 7, 6, 5, 4, 3, 2, 1, 0],
            young: 2e9,
            poisson: 0.3,
            density: 1000.,
        };
        assert_eq!(
            (0..5)
                .map(|n| element.tetrahedron_node(n))
                .collect::<Vec<_>>(),
            [Some(9), Some(8), Some(7), Some(6), None]
        );

        let p = Vec3::new;
        let hp = [
            p(0., 0., 0.),
            p(0., 0., 1.),
            p(1., 0., 1.),
            p(1., 0., 0.),
            p(0., 1., 0.),
            p(0., 1., 1.),
            p(1., 1., 1.),
            p(1., 1., 0.),
        ];
        let hexa = hexa::Element::new(
            hexa::Kind::Hexa8,
            &hp,
            hexa::Material::new(2e9, 0.3, 1000.).unwrap(),
            None,
        )
        .unwrap();
        let current: Vec<Vec3> = hp.iter().map(|&q| moved(r1, q)).collect();
        assert_eq!(table[10][0], 10.);
        close(
            hexa.update_rotation(&current).unwrap().as_flattened(),
            &table[10][1..10],
            "hexa8 rotation",
        );
        let mut bad = current.clone();
        bad[3].y = f64::NAN;
        assert!(hexa.update_rotation(&bad).is_none());
        assert!(hexa.update_rotation(&current[..7]).is_none());
    }
}

mod spring_and_bar_getters {
    use super::rows;
    use chrono_rs::{fea::Mesh, math::Vec3, spring::Spring};

    // ChElementSpring GetSpringCoefficient, GetDampingCoefficient, GetNode.
    #[test]
    fn spring_getters_match_cpp() {
        let c = &rows(include_str!("fea-sections-misc.csv"))[11];
        assert_eq!((c[0], c.len()), (11., 11));
        assert_eq!(
            [Spring::DEFAULT_STIFFNESS, Spring::DEFAULT_DAMPING],
            c[1..3]
        );
        let (a, b) = (Vec3::new(c[5], c[6], c[7]), Vec3::new(c[8], c[9], c[10]));
        let spring = Spring::new(
            [Vec3::new(0.1, 0.2, 0.3), Vec3::new(1.2, -0.4, 0.5)],
            250.,
            0.3,
        )
        .unwrap();
        assert_eq!([spring.stiffness(), spring.damping()], c[3..5]);
        assert_eq!(
            (spring.node(0), spring.node(1), spring.node(2)),
            (Some(a), Some(b), None)
        );
    }

    // ChElementBar GetArea, GetDensity, GetYoungModulus, GetRayleighDamping
    // and GetNode.
    #[test]
    fn bar_getters_match_cpp() {
        let c = &rows(include_str!("fea-sections-misc.csv"))[12];
        assert_eq!((c[0], c.len()), (12., 15));
        let mut mesh = Mesh::new(Vec3::ZERO);
        let a = mesh.add_node(Vec3::new(0.1, 0.2, 0.3), false).unwrap();
        let b = mesh.add_node(Vec3::new(1.2, -0.4, 0.5), false).unwrap();
        let bar = mesh.add_bar(a, b, 0.02, 7800., 2.1e11, 0.015).unwrap();
        let p = mesh.bar_properties(bar).unwrap();
        assert_eq!([p.area, p.density, p.young, p.rayleigh_damping], c[5..9]);
        let x0 = |n: usize| mesh.node(p.node(n).unwrap()).unwrap().reference;
        assert_eq!(
            (x0(0), x0(1)),
            (
                Vec3::new(c[9], c[10], c[11]),
                Vec3::new(c[12], c[13], c[14])
            )
        );
        assert_eq!(p.node(2), None);
        assert!(mesh.bar_properties(1).is_err());
        // The C++ defaults: 1 cm² of a 1000 kg/m³, 10 MPa bar with 0.01 s damping.
        assert_eq!(c[1..5], [1e-4, 1000., 1e7, 0.01]);
    }
}

mod beam_builders {
    use super::rows;
    use chrono_rs::{
        fea::builder::{cable_segment, frame_segment, End, FrameSegment, MAX_ELEMENTS},
        math::{Quat, Vec3},
    };

    const TOL: f64 = 1e-15;
    const A: Vec3 = Vec3::new(0.1, 0.2, -0.3);
    const B: Vec3 = Vec3::new(1.5, -0.4, 0.9);
    const Y: Vec3 = Vec3::new(0., 1., 0.2);

    fn near(x: &[f64], c: &[f64], what: &str) {
        assert_eq!(x.len(), c.len(), "{what}");
        for (n, (a, b)) in x.iter().zip(c).enumerate() {
            assert!((a - b).abs() <= TOL, "{what} {n}: {a} vs {b}");
        }
    }

    // The mesh index of segment node k: the builders that take existing
    // nodes add them to the mesh first, as the generator does.
    fn check(segment: &FrameSegment, row: &[f64], index: impl Fn(usize) -> usize, what: &str) {
        let n = row[1] as usize;
        assert_eq!((segment.nodes.len(), segment.elements.len()), (n + 1, n));
        for (k, node) in segment.nodes.iter().enumerate() {
            let (p, q) = (node.position, node.rotation);
            near(
                &[p.x, p.y, p.z, q.w, q.x, q.y, q.z],
                &row[2 + 7 * k..9 + 7 * k],
                &format!("{what} node {k}"),
            );
        }
        let base = 2 + 7 * (n + 1);
        for (e, (&[i, j], [qa, qb])) in segment
            .elements
            .iter()
            .zip(&segment.reference_rotations)
            .enumerate()
        {
            let r = &row[base + 10 * e..base + 10 * e + 10];
            assert_eq!(
                [index(i) as f64, index(j) as f64],
                r[..2],
                "{what} element {e}"
            );
            near(
                &[qa.w, qa.x, qa.y, qa.z, qb.w, qb.x, qb.y, qb.z],
                &r[2..],
                &format!("{what} element {e} rotations"),
            );
        }
    }

    // ChBuilderBeamTaperedTimoshenko, ChBuilderBeamTaperedTimoshenkoFPM and
    // the one-end ChBuilderBeamEuler: BuildBeam, GetLastBeamNodes and
    // GetLastBeamElements against compiled Chrono.
    #[test]
    fn frame_builders_match_cpp() {
        let table = rows(include_str!("fea-sections-builder.csv"));
        let qa = Quat::from_axis_angle(Vec3::new(1., -1., 2.).normalized(), 0.4);
        let qb = Quat::from_axis_angle(Vec3::new(0., 1., 1.).normalized(), -0.9);
        let na = End::Node {
            position: A,
            rotation: qa,
        };
        let nb = End::Node {
            position: B,
            rotation: qb,
        };
        // From two points: nodes 0..=N are mesh nodes 0..=N.
        check(
            &frame_segment(3, End::Point(A), End::Point(B), Y).unwrap(),
            &table[0],
            |k| k,
            "points",
        );
        // From two nodes: A and B are mesh nodes 0 and 1, the new ones follow.
        let two = |n: usize| {
            move |k: usize| {
                if k == 0 {
                    0
                } else if k == n {
                    1
                } else {
                    k + 1
                }
            }
        };
        let segment = frame_segment(4, na, nb, Y).unwrap();
        check(&segment, &table[1], two(4), "nodes");
        assert!(!segment.nodes[0].created && segment.nodes[1].created && !segment.nodes[4].created);
        // The FPM builder lays out the same nodes.
        check(&segment, &table[3], two(4), "FPM nodes");
        // From a node to a point (tapered and Euler).
        check(
            &frame_segment(2, na, End::Point(B), Y).unwrap(),
            &table[2],
            |k| k,
            "node to point",
        );
        check(
            &frame_segment(3, na, End::Point(B), Y).unwrap(),
            &table[4],
            |k| k,
            "Euler node to point",
        );
    }

    #[test]
    fn frame_builders_reject_bad_layouts() {
        let node = End::Node {
            position: B,
            rotation: Quat::IDENTITY,
        };
        assert!(frame_segment(0, End::Point(A), End::Point(B), Y).is_none());
        assert!(frame_segment(MAX_ELEMENTS + 1, End::Point(A), End::Point(B), Y).is_none());
        assert!(frame_segment(2, End::Point(A), node, Y).is_none());
        // An up direction parallel to B - A takes the fallback axis of
        // SetFromAxisX instead of failing, as in C++.
        let parallel = frame_segment(2, End::Point(A), End::Point(A + Y), Y).unwrap();
        assert!(parallel.rotation.is_finite());
        assert!(
            frame_segment(2, End::Point(A), End::Point(Vec3::new(f64::NAN, 0., 0.)), Y).is_none()
        );
        assert_eq!(
            frame_segment(MAX_ELEMENTS, End::Point(A), End::Point(B), Y)
                .unwrap()
                .elements
                .len(),
            MAX_ELEMENTS
        );
    }

    // ChBuilderCableANCF, both BuildBeam overloads.
    #[test]
    fn cable_builder_matches_cpp() {
        let table = rows(include_str!("fea-sections-builder.csv"));
        for (row, n, first) in [(&table[5], 4usize, 0usize), (&table[6], 3, 2)] {
            let s = cable_segment(n, A, B).unwrap();
            assert_eq!(row[1] as usize, n);
            for (k, p) in s.positions.iter().enumerate() {
                let d = s.direction;
                near(
                    &[p.x, p.y, p.z, d.x, d.y, d.z],
                    &row[3 + 6 * k..9 + 6 * k],
                    &format!("cable node {k}"),
                );
            }
            let base = 3 + 6 * (n + 1);
            for (e, &[i, j]) in s.elements.iter().enumerate() {
                assert_eq!(
                    [(first + i) as f64, (first + j) as f64],
                    row[base + 2 * e..base + 2 * e + 2]
                );
            }
            if first > 0 {
                // SetRestLength of the connectivity overload; the plain one
                // leaves the element default until its setup.
                near(&[s.rest_length], &row[2..3], "rest length");
                let (mut nodes, mut nbrs) = (vec![vec![0, 1]], vec![vec![0], vec![0]]);
                s.connect(first, &mut nodes, &mut nbrs).unwrap();
                let mut flat = vec![nodes.len() as f64];
                for l in &nodes {
                    flat.push(l.len() as f64);
                    flat.extend(l.iter().map(|&k| k as f64));
                }
                flat.push(nbrs.len() as f64);
                for l in &nbrs {
                    flat.push(l.len() as f64);
                    flat.extend(l.iter().map(|&k| k as f64));
                }
                assert_eq!(flat[..], row[base + 2 * n..]);
                // A first index past the neighbour lists is refused unchanged.
                let before = (nodes.clone(), nbrs.clone());
                assert!(s.connect(nbrs.len() + 1, &mut nodes, &mut nbrs).is_none());
                assert_eq!((nodes, nbrs), before);
            }
        }
        assert!(cable_segment(0, A, B).is_none());
        assert!(cable_segment(2, A, Vec3::new(0., f64::INFINITY, 0.)).is_none());
    }
}
