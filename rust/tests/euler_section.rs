//! Replays src/tests/rust/euler-section.sh: the section classes of ChBeamSectionEuler.h with their artificial inertia,
//! the switches of the inertial matrices, their setters and defaults, and free beams with a spin. The generator lists the
//! columns.
use chrono_rs::beam::cosserat::InertiaOptions;
use chrono_rs::beam::euler::{
    GenericSection, Load, Member, MemberOptions, MemberSection, Motion, Shape, SimpleSection,
};
use chrono_rs::beam::{Section as Placement, SectionMass};
use chrono_rs::math::{Frame, Quat, Vec3};

fn rows(code: f64) -> Vec<Vec<f64>> {
    let all: Vec<Vec<f64>> = include_str!("euler-section.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(all.len(), 121);
    all.into_iter()
        .filter(|r| r[0] == code)
        .map(|r| r[1..].to_vec())
        .collect()
}

/// The largest error in a set of values, relative to their largest entry or 1e-300.
fn error(got: &[f64], want: &[f64]) -> f64 {
    assert_eq!(got.len(), want.len());
    let scale = want.iter().fold(1e-300_f64, |m, x| m.max(x.abs()));
    let worst = got
        .iter()
        .zip(want)
        .fold(0_f64, |m, (g, w)| m.max((g - w).abs()));
    assert!(got.iter().all(|x| x.is_finite()));
    worst / scale
}

const CENTER: [f64; 2] = [0.007, -0.004];
const YOUNG: f64 = 2e7;
const SHEAR: f64 = 8e6;

fn rectangle(y: f64, z: f64) -> Shape {
    Shape::Rectangular {
        width_y: y,
        width_z: z,
    }
}

fn section(id: usize, factor: f64) -> MemberSection {
    if id <= 4 {
        let mut s = SimpleSection {
            rayleigh: id >= 3,
            ..SimpleSection::default()
        };
        if factor != SectionMass::ARTIFICIAL_INERTIA {
            s.artificial_inertia = factor;
        }
        // The section 0 keeps every default, with the damping of C++ too.
        if id > 0 {
            (s.alpha, s.beta) = (0.5, 0.004);
            (s.young, s.shear, s.density) = (YOUNG, SHEAR, 1250.);
        }
        match id {
            1 | 3 => s.set_shape(rectangle(0.04, 0.025)).unwrap(),
            2 => (s.area, s.iyy, s.izz, s.j) = (9e-4, 7e-8, 1.2e-7, 1.5e-7),
            4 => s.set_shape(Shape::Circular { diameter: 0.035 }).unwrap(),
            _ => {}
        }
        return MemberSection::Simple(s, Placement::default());
    }
    let mut s = match id {
        5 => GenericSection::default(),
        7 => GenericSection::rayleigh(),
        _ => {
            let mut mass = SectionMass {
                mass_per_length: 1.125,
                mass_center: CENTER,
                ..SectionMass::default()
            };
            match id {
                6 => mass.set_polar_inertia_about_line(0.0004).unwrap(),
                8 => {
                    let [y, z] = CENTER;
                    let yy = 0.00012 - 1.125 * z * z;
                    let zz = 0.00021 - 1.125 * y * y;
                    mass.transverse_inertia_per_length = Some([yy, zz, -0.00006 - 1.125 * y * z]);
                    mass.polar_inertia_per_length = yy + zz;
                }
                _ => mass.set_main_inertias([0.0001, 0.00016, 0.42]).unwrap(),
            }
            GenericSection {
                ea: 18000.,
                gj: 1.2,
                eiy: 1.35,
                eiz: 2.5,
                placement: Placement {
                    rotation: 0.37,
                    centroid: [0.004, -0.007],
                    shear_center: [-0.01, 0.003],
                },
                mass,
                ..GenericSection::default()
            }
        }
    };
    if factor != SectionMass::ARTIFICIAL_INERTIA {
        s.mass.artificial_inertia = factor;
    }
    (s.alpha, s.beta) = (0.5, 0.004);
    MemberSection::Generic(s)
}

fn generic(id: usize, factor: f64) -> GenericSection {
    match section(id, factor) {
        MemberSection::Simple(s, p) => s.generic(p).unwrap(),
        MemberSection::Generic(s) => s,
        MemberSection::Homogeneous(..) => unreachable!(),
    }
}

fn options(mode: f64) -> InertiaOptions {
    InertiaOptions {
        damping: mode != 1.,
        stiffness: mode != 2.,
        numerical: mode == 3.,
    }
}

#[test]
fn sectional_inertia() {
    // Closed forms, then the matrices by forward differences of 1e-8.
    let mut worst = [0_f64; 3];
    for row in rows(1.) {
        let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let (id, mode) = (row[0] as usize, row[2]);
        let mass = generic(id, row[1]).mass;
        let r = mass.inertia_with(v(3), v(6), v(9), options(mode)).unwrap();
        for (k, m) in [r.mass, r.damping, r.stiffness].iter().enumerate() {
            let want = &row[12 + 36 * k..48 + 36 * k];
            if mode == 3. && k > 0 {
                // One rounding unit of the inertial wrench over the step 1e-8.
                let wrench = row[126..132].iter().fold(0_f64, |m, x| m.max(x.abs()));
                let pairs = m.as_flattened().iter().zip(want);
                let e = pairs.fold(0_f64, |e, (g, w)| e.max((g - w).abs()));
                // Both codes round alike in a section without offset, which shows the size of the step.
                let kind = if [4, 6, 8, 9].contains(&id) { 1 } else { 2 };
                worst[kind] = worst[kind].max(e / wrench);
            } else {
                worst[0] = worst[0].max(error(m.as_flattened(), want));
            }
        }
        let wrench = |w: chrono_rs::beam::Reaction| {
            [
                w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z,
            ]
        };
        for (k, w) in [r.quadratic, r.total].into_iter().enumerate() {
            // Force and torque differ by the scale of the lengths.
            for half in 0..2 {
                let at = 3 * half;
                let want = &row[120 + 6 * k + at..123 + 6 * k + at];
                worst[0] = worst[0].max(error(&wrench(w)[at..at + 3], want));
            }
        }
    }
    println!("section inertia: {:?}", worst.map(|e| format!("{e:.1e}")));
    assert!(worst[0] < CLOSED && worst[1] < DIFFERENCES && worst[2] < 1e-9);
}
// Measured 1.1e-15 of the largest entry of each matrix or vector, and 1.3e-8 of the inertial wrench.
const CLOSED: f64 = 1e-14;
const DIFFERENCES: f64 = 1e-7;

#[test]
fn section_values() {
    let mut worst = 0_f64;
    for row in rows(2.) {
        let s = generic(row[0] as usize, SectionMass::ARTIFICIAL_INERTIA);
        let p = s.placement;
        let got = [
            [s.ea, s.gj, s.eiy, s.eiz].as_slice(),
            &[p.rotation, p.centroid[0], p.centroid[1]],
            &p.shear_center,
            &[s.mass.mass_per_length, s.mass.polar_inertia_about_line()],
            &[s.alpha, s.beta],
        ]
        .concat();
        for (g, w) in got.iter().zip(&row[1..]) {
            worst = worst.max(error(&[*g], &[*w]));
        }
    }
    let mut s = SimpleSection::default();
    for row in rows(3.) {
        match row[0] as usize {
            1 => s.set_shape(rectangle(0.04, 0.025)).unwrap(),
            2 => s.young = YOUNG,
            3 => s.set_shear_from_poisson(0.1).unwrap(),
            4 => s.set_shape(rectangle(0.02, 0.05)).unwrap(),
            5 => s.set_shape(Shape::Circular { diameter: 0.035 }).unwrap(),
            6 => s.shear = SHEAR,
            7 => s.density = 1250.,
            8 => s.area = 9e-4,
            9 => s.iyy = 7e-8,
            10 => s.izz = 1.2e-7,
            11 => s.j = 1.5e-7,
            12 => s.ksy = 0.7,
            13 => s.ksz = 0.9,
            _ => {}
        }
        let got = [
            s.area, s.iyy, s.izz, s.j, s.ksy, s.ksz, s.young, s.shear, s.density,
        ];
        for (g, w) in got.iter().zip(&row[1..]) {
            worst = worst.max(error(&[*g], &[*w]));
        }
    }
    println!("section values {worst:.2e}");
    // Measured 2.1e-16.
    assert!(worst < 2e-15);
    let kept = s;
    assert!(s.set_shape(rectangle(-1., 1.)).is_none());
    assert!(s
        .set_shape(Shape::Circular { diameter: f64::NAN })
        .is_none());
    for poisson in [-1., -2., f64::NAN, f64::INFINITY] {
        assert!(s.set_shear_from_poisson(poisson).is_none());
    }
    assert_eq!(s, kept);
    assert!(s.is_valid());
    for bad in [
        SimpleSection { ksz: 0., ..s },
        SimpleSection { iyy: -1., ..s },
        SimpleSection {
            density: f64::INFINITY,
            ..s
        },
        SimpleSection {
            young: 1e308,
            area: 1e10,
            ..s
        },
        SimpleSection { beta: -1., ..s },
        SimpleSection {
            artificial_inertia: -1e-9,
            ..s
        },
    ] {
        assert!(!bad.is_valid(), "{bad:?}");
    }
}

#[test]
fn principal_moments() {
    let mut worst = 0_f64;
    for row in rows(4.) {
        let mu = row[0];
        let [y, z] = [row[1], row[2]];
        let mut mass = SectionMass {
            mass_per_length: mu,
            mass_center: [y, z],
            artificial_inertia: 0.25,
            ..SectionMass::default()
        };
        assert!(mass.main_inertias().is_none());
        mass.set_main_inertias([row[3], row[4], row[5]]).unwrap();
        assert_eq!(mass.artificial_inertia, 0.25);
        let [yy, zz, yz] = mass.transverse_inertia_per_length.unwrap();
        let line = [yy + mu * z * z, zz + mu * y * y, yz + mu * y * z];
        let mut got = mass.main_inertias().unwrap();
        worst = worst.max(error(&line, &row[6..9]));
        if row[3] == row[4] {
            // Equal moments have no axes: the angle of either code is that of the rounding.
            got[2] = row[11];
        }
        worst = worst.max(error(&got[..2], &row[9..11]));
        worst = worst.max(error(&got[2..], &row[11..]));

        let before = format!("{mass:?}");
        for bad in [
            [0., 1., 0.],
            [1., -1., 0.],
            [1., 1., f64::NAN],
            [1e308, 1e308, 0.],
        ] {
            assert!(mass.set_main_inertias(bad).is_none(), "{bad:?}");
        }
        // The polar moment of a Rayleigh section is the sum of the others.
        assert!(mass.set_polar_inertia_about_line(9.).is_none());
        assert_eq!(format!("{mass:?}"), before);
    }
    println!("principal moments {worst:.2e}");
    // Measured 1.3e-16.
    assert!(worst < 1e-15);
    let mut mass = generic(6, 0.).mass;
    for bad in [0., 1.125 * 6.5e-5, f64::NAN, f64::INFINITY] {
        assert!(mass.set_polar_inertia_about_line(bad).is_none());
    }
    assert!((mass.polar_inertia_about_line() - 0.0004).abs() < 1e-18);
}

const DT: f64 = 1. / 512.;

fn beam(id: usize, factor: f64, mode: f64) -> Motion {
    let end = Vec3::new(0.5, 0.25, -0.25);
    let mut m = Motion::build(Vec3::ZERO, end, Vec3::Z, 3, section(id, factor), &[]).unwrap();
    for element in 0..3 {
        let set = MemberOptions {
            inertia: options(mode),
            ..MemberOptions::default()
        };
        assert!(m.set_member_options(element, set));
        assert_eq!(m.member_options(element), Some(set));
    }
    let spin = Vec3::new(12., -7., 9.);
    let nodes: Vec<_> = m
        .nodes()
        .iter()
        .map(|n| (Frame::new(n.position, n.rotation), Vec3::ZERO, spin))
        .collect();
    assert!(m.set_nodes(&nodes));
    m
}

#[test]
fn spinning_beams() {
    let gravity = Vec3::new(0., 0., -9.81);
    // Positions, rotations, velocities, end forces, member matrix.
    let mut all = [[0_f64; 5]; 2];
    let mut motion = None;
    let mut ends = Vec::new();
    for row in rows(5.) {
        let step = row[3];
        if step == 0. {
            motion = Some(beam(row[0] as usize, row[1], row[2]));
        }
        let m = motion.as_mut().unwrap();
        let worst = &mut all[usize::from(row[2] == 3.)];
        if step > 0. {
            for _ in 0..4 {
                m.step(DT, gravity, &[Load::default(); 4]).unwrap();
            }
        }
        let mut speeds = (vec![], vec![]);
        for (n, want) in m.nodes().iter().zip(row[4..56].as_chunks::<13>().0) {
            let p = [n.position.x, n.position.y, n.position.z];
            worst[0] = worst[0].max((0..3).fold(0., |e, i| e.max((p[i] - want[i]).abs())));
            let q = Quat::new(want[3], want[4], want[5], want[6]);
            let turn = (n.rotation.conjugate() * q).vector().norm();
            worst[1] = worst[1].max(2. * turn);
            speeds.0.extend([n.velocity.x, n.velocity.y, n.velocity.z]);
            speeds.0.extend([n.spin.x, n.spin.y, n.spin.z]);
            speeds.1.extend(&want[7..13]);
        }
        worst[2] = worst[2].max(error(&speeds.0, &speeds.1));
        if step == 12. {
            ends.push(speeds.1);
        }
        let mut forces = vec![];
        for l in m.internal_forces().flatten() {
            forces.extend([l.force.x, l.force.y, l.force.z]);
            forces.extend([l.torque.x, l.torque.y, l.torque.z]);
        }
        worst[3] = worst[3].max(
            forces
                .iter()
                .zip(&row[56..92])
                .fold(0., |e: f64, (g, w)| e.max((g - w).abs())),
        );
        let h = m.member_tangent(1, DT).unwrap();
        worst[4] = worst[4].max(error(h.as_flattened(), &row[92..]));
    }
    for (worst, bounds) in all.into_iter().zip(MOTION) {
        println!("spinning beams: {:?}", worst.map(|e| format!("{e:.1e}")));
        for (e, bound) in worst.into_iter().zip(bounds) {
            assert!(e < bound, "{e:e} {bound:e}");
        }
    }
    // Every switch and every section gives its own motion.
    assert_eq!(ends.len(), 8);
    for (i, a) in ends.iter().enumerate() {
        for b in &ends[..i] {
            assert!(error(a, b) > 1e-9);
        }
    }
}
// Position (m), rotation (rad), speeds relative to the largest, end forces (N, N m; up to 25) and the member matrix
// relative to its largest entry. Measured with the closed forms, then with the forward differences, whose rounding the
// steps carry on:
// 6.1e-16, 4.7e-14, 2.3e-13, 3.1e-11, 1.4e-15
// 6.6e-11, 2.0e-9, 7.1e-9, 2.5e-8, 8.9e-11
const MOTION: [[f64; 5]; 2] = [
    [5e-15, 4e-13, 2e-12, 3e-10, 1e-14],
    [4e-10, 1e-8, 7e-8, 2e-7, 5e-10],
];

#[test]
fn no_artificial_inertia_and_rejections() {
    let s = generic(1, 0.);
    let r = s.mass.inertia(Vec3::X, Vec3::ZERO, Vec3::ZERO).unwrap();
    assert_eq!([r.mass[4][4], r.mass[5][5]], [0.; 2]);
    let member = |mass| {
        let section = MemberSection::Generic(GenericSection { mass, ..s });
        Motion::assemble(
            &[Frame::IDENTITY, Frame::new(Vec3::X, Quat::IDENTITY)],
            &[Member {
                nodes: [0, 1],
                up: Vec3::Y,
                section,
            }],
            &[0],
        )
    };
    // The mass matrix is singular, the matrix of a step is not: the beam bends under its weight.
    let mut motion = member(s.mass).unwrap();
    for _ in 0..5 {
        motion.step(1e-3, Vec3::new(0., -9.81, 0.), &[]).unwrap();
    }
    let tip = motion.nodes()[1];
    assert!(tip.position.is_finite() && tip.rotation.is_finite() && tip.position.y < -1e-6);
    for artificial_inertia in [-1e-12, f64::NAN, f64::INFINITY, f64::MAX] {
        let mass = SectionMass {
            artificial_inertia,
            mass_per_length: 10.,
            ..s.mass
        };
        assert!(mass.inertia(Vec3::X, Vec3::ZERO, Vec3::ZERO).is_err());
        assert!(member(mass).is_none());
    }
}
