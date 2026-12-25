//! Replay of the queries of the ANCF elements that the element replays leave out: dimensions, nodal masses, section
//! frames and displacements, checkpoint block, deflection. Reference: src/tests/rust/fea-ancf-queries.sh.
use chrono_rs::ancf_core::solid::{Method, Solid};
use chrono_rs::beam::ancf::{CableElement, CableSection};
use chrono_rs::beam_ancf::MaterialBeamAncf;
use chrono_rs::fea::element_traits::BeamElement;
use chrono_rs::hexa::Material as BrickMaterial;
use chrono_rs::hexa_ancf::MaterialHexaAncf;
use chrono_rs::hexa_ancf_3813::{Hexa3813, JacobianType, Law};
use chrono_rs::hexa_ancf_3813_9::Hexa3813x9;
use chrono_rs::math::Vec3;
use chrono_rs::tetra::Rayleigh;
use chrono_rs::{beam_ancf_3243, beam_ancf_3333, hexa_ancf_3843};
use chrono_rs::{shell_ancf, shell_ancf_3443, shell_ancf_3833};
use std::collections::BTreeMap;

const LENGTHS: [f64; 3] = [1., 1.1, 0.9];
type Rows = BTreeMap<(u32, u32), Vec<Vec<f64>>>;

fn rows() -> Rows {
    let mut out = Rows::new();
    for line in include_str!("fea-ancf-queries.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        out.entry((v[0] as u32, v[1] as u32))
            .or_default()
            .push(v[2..].to_vec());
    }
    assert_eq!(out.values().map(Vec::len).sum::<usize>(), 95);
    out
}

// The largest difference, absolute below 1 and relative above.
#[derive(Default)]
struct Error(f64);
impl Error {
    fn check(&mut self, got: &[f64], want: &[f64], bound: f64) {
        assert_eq!(got.len(), want.len());
        for (a, b) in got.iter().zip(want) {
            let e = (a - b).abs() / b.abs().max(1.);
            assert!(e <= bound, "{a} against {b}: {e:e}");
            self.0 = self.0.max(e);
        }
    }
}

// Measured 2.2e-16.
const FRAME: f64 = 2e-15;
// Measured 7.2e-15 (shell 3443), 1.3e-16 for the shell 3423.
const MASS: f64 = 5e-14;

fn layers() -> Vec<(f64, f64)> {
    vec![(0.04, 0.2), (0.06, -0.1)]
}

fn solid(kind: u32, x0: &[f64]) -> Solid {
    let m = Method::ContInt;
    let beam = MaterialBeamAncf::isotropic(1000., 2e6, 0.3, 0.8, 0.9).unwrap();
    let [x, y, _] = LENGTHS;
    match kind {
        3243 => beam_ancf_3243::new(x0, [x, 0.1, 0.2], &beam, 0., m).unwrap(),
        3333 => beam_ancf_3333::new(x0, [0.1, 0.2], &beam, 0., m)
            .unwrap()
            .with_lengths(&[x])
            .unwrap(),
        3443 | 3833 => {
            let l: Vec<_> = layers()
                .into_iter()
                .map(|(thickness, angle)| shell_ancf_3443::Layer {
                    thickness,
                    angle,
                    material: shell_ancf_3443::Material::isotropic(1000., 2e6, 0.3).unwrap(),
                })
                .collect();
            if kind == 3443 {
                shell_ancf_3443::new(x0, x, y, &l, 0., 0.01, m).unwrap()
            } else {
                shell_ancf_3833::new(x0, &l, 0., 0.01, m)
                    .unwrap()
                    .with_lengths(&[x, y])
                    .unwrap()
            }
        }
        _ => {
            let b = MaterialHexaAncf::isotropic(1000., 2e6, 0.3).unwrap();
            hexa_ancf_3843::new(x0, LENGTHS, &b, 0., m).unwrap()
        }
    }
}

fn three(v: &[f64]) -> [f64; 3] {
    v.try_into().unwrap()
}

fn frame((p, q): ([f64; 3], chrono_rs::math::Quat)) -> Vec<f64> {
    p.into_iter().chain([q.w, q.x, q.y, q.z]).collect()
}

fn nodes_mass(got: &[f64]) -> Vec<f64> {
    got.iter().map(|m| 0.25 + m).collect()
}

#[test]
fn the_compact_elements_match_the_compiled_classes() {
    let rows = rows();
    let (mut frames, mut masses) = (Error::default(), Error::default());
    for kind in [3243, 3333, 3443, 3833, 3843] {
        let row = |code| &rows[&(kind, code)];
        let e = solid(kind, &row(0)[0]);
        let x = &row(1)[0];
        assert_eq!(e.dimensions().to_vec(), row(3)[0]);
        masses.check(&nodes_mass(&e.nodal_masses()), &row(4)[0], MASS);
        for r in row(5) {
            let got = e.section_frame(x, three(&r[..3])).unwrap();
            frames.check(&frame(got), &r[3..], FRAME);
        }
        let quirky = e.clone().with_compiled_quirks(true);
        for r in row(6) {
            let incoming = [[1., 2., 3.], [4., 5., 6.]];
            let got = quirky
                .section_displacement(x, three(&r[..3]), incoming)
                .unwrap();
            assert_eq!(got.as_flattened(), &r[3..]);
        }
        if kind < 3400 {
            for r in row(7) {
                let mut got = e.section_strain([1., 2., 3.]).to_vec();
                let force_torque = e.section_force_torque([1., 2., 3.], [4., 5., 6.]);
                got.extend(force_torque.as_flattened());
                assert_eq!(got, r[1..]);
            }
        }
    }
    println!("compact: frames {:e}, masses {:e}", frames.0, masses.0);
}

// The reference coordinates after the rotation `r` about their origin and the translation `t`. Position vectors turn and
// move, gradients only turn.
fn moved(x0: &[f64], node_vectors: usize, r: Vec3, t: [f64; 3]) -> Vec<f64> {
    let q = chrono_rs::math::Quat::from_rotation_vector(r).unwrap();
    let (vectors, _) = x0.as_chunks::<3>();
    vectors
        .iter()
        .enumerate()
        .flat_map(|(i, c)| {
            let w = q.rotate(Vec3::new(c[0], c[1], c[2]));
            let t = if i % node_vectors == 0 { t } else { [0.; 3] };
            [w.x + t[0], w.y + t[1], w.z + t[2]]
        })
        .collect()
}

#[test]
fn the_documented_displacement_is_that_of_a_rigid_motion() {
    let rows = rows();
    let (r, t) = (Vec3::new(1.4, -0.9, 0.8), [0.3, -0.2, 0.5]);
    let q = chrono_rs::math::Quat::from_rotation_vector(r).unwrap();
    // Measured 4.4e-16.
    let mut error = Error::default();
    let mut check = |got: [[f64; 3]; 2], p0: [f64; 3]| {
        let p0 = Vec3::new(p0[0], p0[1], p0[2]);
        let d = q.rotate(p0) - p0;
        let want = [d.x + t[0], d.y + t[1], d.z + t[2], r.x, r.y, r.z];
        error.check(got.as_flattened(), &want, 4e-15);
    };
    for (kind, vectors) in [(3243, 4), (3333, 3), (3443, 4), (3833, 3), (3843, 4)] {
        let x0 = &rows[&(kind, 0)][0];
        let e = solid(kind, x0);
        let x = moved(x0, vectors, r, t);
        for row in &rows[&(kind, 5)] {
            let p = three(&row[..3]);
            let got = e.section_displacement(&x, p, [[9.; 3]; 2]).unwrap();
            check(got, e.point(x0, p[0], p[1], p[2]).unwrap());
        }
    }
    let x0: [f64; 24] = rows[&(3423, 0)][0].as_slice().try_into().unwrap();
    let e = shell(&x0);
    let x: [f64; 24] = moved(&x0, 2, r, t).try_into().unwrap();
    let got = e.section_displacement(&x, 0.3, -0.6).unwrap();
    check(got, e.section_point(&x0, 0.3, -0.6).unwrap());
    println!("rigid motion: {:e}", error.0);
}

fn shell(x0: &[f64; 24]) -> shell_ancf::Element {
    let l: Vec<_> = layers()
        .into_iter()
        .map(|(thickness, angle)| shell_ancf::Layer {
            thickness,
            angle,
            material: shell_ancf::Material::isotropic(1000., 2e6, 0.3).unwrap(),
        })
        .collect();
    shell_ancf::Element::new(x0, LENGTHS[0], LENGTHS[1], &l, 0.).unwrap()
}

#[test]
fn the_shell_3423_matches_the_compiled_class() {
    let rows = rows();
    let row = |code| &rows[&(3423, code)];
    let block = |code: u32| -> [f64; 24] { row(code)[0].as_slice().try_into().unwrap() };
    let (x0, x, v) = (block(0), block(1), block(2));
    let mut e = shell(&x0);
    let (mut frames, mut masses, mut eas) = (Error::default(), Error::default(), Error::default());
    assert_eq!(
        vec![e.length_x(), e.length_y(), e.thickness()],
        row(3)[0].clone()
    );
    masses.check(&nodes_mass(&e.nodal_masses()), &row(4)[0], MASS);
    let quirky = e.clone().with_compiled_quirks(true);
    for r in row(5) {
        let got = e.section_frame(&x, r[0], r[1]).unwrap();
        frames.check(&frame(got), &r[3..], FRAME);
    }
    for r in row(6) {
        let got = quirky.section_displacement(&x, r[0], r[1]).unwrap();
        frames.check(got.as_flattened(), &r[3..], FRAME);
    }
    for r in row(8) {
        frames.check(&e.section_point(&x, r[0], r[1]).unwrap(), &r[3..6], FRAME);
        for (incoming, want) in [([0.; 3], &r[6..9]), ([1., 2., 3.], &r[9..12])] {
            let got = quirky
                .section_velocity_norm(&v, r[0], r[1], incoming)
                .unwrap();
            frames.check(&got, want, FRAME);
        }
        // Documented: the velocity of the point, whatever the argument holds.
        let got = e
            .section_velocity_norm(&v, r[0], r[1], [1., 2., 3.])
            .unwrap();
        assert_eq!(got, e.section_point(&v, r[0], r[1]).unwrap());
    }
    frames.check(
        &[e.deflection(&x0).unwrap(), e.deflection(&x).unwrap()],
        &row(9)[0],
        FRAME,
    );
    // The compiled element evaluates the reference first, then the current coordinates.
    e.internal_forces(&x0, &[0.; 24]).unwrap();
    e.internal_forces(&x, &v).unwrap();
    // Measured 1.0e-12: the parameters come from a linear solve.
    eas.check(&e.internal_state(), &row(10)[0], 1e-11);
    println!(
        "3423: frames {:e}, masses {:e}, checkpoint {:e}",
        frames.0, masses.0, eas.0
    );
}

#[test]
fn a_checkpoint_restores_the_enhanced_parameters() {
    let rows = rows();
    let x0: [f64; 24] = rows[&(3423, 0)][0].as_slice().try_into().unwrap();
    let x: [f64; 24] = rows[&(3423, 1)][0].as_slice().try_into().unwrap();
    let block = rows[&(3423, 10)][0].clone();
    let mut e = shell(&x0);
    let empty = e.internal_state();
    assert_eq!(empty.len(), 69);
    for (at, value) in [
        (0, 1.),
        (0, f64::NAN),
        (1, 1.),
        (2, 5.),
        (8, 4.),
        (3, f64::NAN),
        (40, f64::INFINITY),
    ] {
        let mut bad = block.clone();
        bad[at] = value;
        assert!(e.load_internal_state(&bad).is_err(), "{at}");
        assert_eq!(e.internal_state(), empty);
    }
    for bad in [&block[..0], &block[..1], &block[..68]] {
        assert!(e.load_internal_state(bad).is_err());
    }
    e.load_internal_state(&block).unwrap();
    assert_eq!(e.internal_state(), block);
    // From the converged parameters the next evaluation needs no step.
    e.internal_forces(&x, &[0.; 24]).unwrap();
    assert_eq!(
        e.eas_parameters().as_flattened(),
        [&block[3..8], &block[37..42]].concat()
    );
}

fn brick(x0: &[f64]) -> Hexa3813 {
    let material = BrickMaterial {
        young: 2e6,
        poisson: 0.3,
        density: 1000.,
        damping: Rayleigh::default(),
    };
    Hexa3813::new(x0, LENGTHS, &material, Law::LinearElastic).unwrap()
}

#[test]
fn the_brick_3813_matches_the_compiled_class() {
    let rows = rows();
    let row = |code| &rows[&(3813, code)][0];
    let mut e = brick(row(0));
    assert_eq!(e.number(), 0);
    e.set_number(7);
    assert_eq!(e.lengths().to_vec(), *row(3));
    let mut got = vec![f64::from(e.number())];
    got.extend(e.initial_positions().as_flattened());
    assert_eq!(got, *row(11));

    e.set_jacobian_type(JacobianType::Numerical);
    e.set_eas_parameters(std::array::from_fn(|i| 0.01 * (i + 1) as f64))
        .unwrap();
    let mut got = e.internal_forces(row(1), &[0.; 24]).unwrap();
    got.extend(e.eas_parameters());
    // Measured 1.8e-13.
    let mut error = Error::default();
    error.check(&got, row(12), 1.5e-12);
    // Nothing is stored for a stiffness, and the analytical mode moves the parameters.
    assert!(e.krm(1., 0., 0.).is_err());
    assert!(e.internal_forces(&[f64::NAN; 24], &[0.; 24]).is_err());
    assert!(e.internal_forces(&[1e200; 24], &[0.; 24]).is_err());
    e.set_jacobian_type(JacobianType::Analytical);
    let analytical = e.internal_forces(row(1), &[0.; 24]).unwrap();
    assert_ne!(analytical, got[..24]);
    assert_ne!(e.eas_parameters().to_vec(), row(12)[24..]);
    println!("3813: {:e}", error.0);
}

#[test]
fn the_brick_3813_9_keeps_its_dimensions() {
    let mut x0 = rows()[&(3813, 0)][0].clone();
    x0.extend([0.; 9]);
    let material = BrickMaterial {
        young: 2e6,
        poisson: 0.3,
        density: 1000.,
        damping: Rayleigh::default(),
    };
    let e = Hexa3813x9::new(&x0, LENGTHS, &material, 0.).unwrap();
    assert_eq!(e.dimensions().to_vec(), rows()[&(38139, 3)][0]);
}

fn block(v: &[f64]) -> [Vec3; 4] {
    std::array::from_fn(|i| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]))
}

fn cable(q0: [Vec3; 4]) -> CableElement {
    let section = CableSection {
        young: 1e8,
        ..CableSection::with_diameter(0.02)
    };
    CableElement::new(&section, q0).unwrap()
}

#[test]
fn the_cable_matches_the_compiled_class() {
    let rows = rows();
    let row = |code| &rows[&(0, code)];
    let q = block(&row(1)[0]);
    let e = cable(block(&row(0)[0]));
    let s = e.section();
    let got = [s.area, s.inertia, s.young, s.density, e.linear_density()];
    // Measured 0.
    let mut error = Error::default();
    error.check(&got, &row(3)[0], 1e-15);
    error.check(&[CableElement::current_length(q)], &row(13)[0], 1e-15);
    println!("cable: {:e}", error.0);
    let quirky = e.clone().with_compiled_quirks(true);
    let incoming = [Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.)];
    let flat = |v: [Vec3; 2]| v.map(|v| [v.x, v.y, v.z]).as_flattened().to_vec();
    for (d, f) in row(6).iter().zip(row(7)) {
        assert_eq!(flat(e.section_displacement(d[0]).unwrap()), d[3..]);
        let got = quirky.section_force_torque(f[0], q, incoming).unwrap();
        assert_eq!(flat(got), f[1..]);
    }
    for (eta, q) in [(1.5, q), (f64::NAN, q), (0., [Vec3::ZERO; 4])] {
        assert!(e.section_force_torque(eta, q, incoming).is_none());
    }
    assert!(quirky.section_force_torque(2., q, incoming).is_none());
}

// The documented section force balances the generalized internal force of the ends.
#[test]
fn the_section_force_of_the_cable_balances_its_ends() {
    let z = Vec3::ZERO;
    let q0 = [z, Vec3::X, Vec3::new(2., 0., 0.), Vec3::X];
    let e = cable(q0);
    let ea = e.section().young * e.section().area;
    let rest = e.section_force_torque(0.3, q0, [Vec3::X; 2]).unwrap();
    assert_eq!(rest, [z; 2]);
    // Uniform stretch 1.1: the end force of the element is the traction. Measured 1.1e-16.
    let k = 1.1;
    let q = [z, Vec3::X * k, Vec3::new(2. * k, 0., 0.), Vec3::X * k];
    let [force, torque] = e.section_force_torque(-0.4, q, [z; 2]).unwrap();
    let ends = e.internal_forces(q, [z; 4]).unwrap();
    let mut error = Error::default();
    error.check(&[force.x / ea], &[ends[0] / ea], 1e-15);
    error.check(&[force.x / ea], &[0.5 * (k * k - 1.) * k], 1e-15);
    println!("cable stretch: {:e}", error.0);
    assert_eq!([force.y, force.z, torque.x, torque.y, torque.z], [0.; 5]);
    // A parabola in the plane x y with the small curvature 1e-4 1/m: the moment is E I times the curvature about z.
    // Measured 0.
    let c = 1e-4;
    let y = |x: f64| Vec3::new(x, 0.5 * c * x * x, 0.);
    let slope = |x: f64| Vec3::new(1., c * x, 0.);
    let q = [y(-1.), slope(-1.), y(1.), slope(1.)];
    let ei = e.section().young * e.section().inertia;
    let [_, torque] = e.section_force_torque(0., q, [z; 2]).unwrap();
    let mut error = Error::default();
    error.check(&[torque.z / (ei * c)], &[1.], 1e-15);
    println!("cable bending: {:e}", error.0);
    let ends = e.internal_forces(q, [z; 4]).unwrap();
    // The slope forces of the ends are the couple of that moment, up to the axial strain of the slope. Measured 4.0e-5.
    let couple = [ends[4] / (ei * c), -ends[10] / (ei * c)];
    Error::default().check(&couple, &[1., 1.], 1e-4);
}

// Virtual work of a bent and stretched cable in the plane x y: the internal forces do `-(N ds' + M dphi')` over the
// reference length for every nodal displacement, with the stretch s' = |r'| and the turn phi' = |r' x r''| / |r'|^2.
#[test]
fn the_section_force_of_a_bent_cable_does_the_work_of_its_ends() {
    let v = |x: f64, y: f64| Vec3::new(x, y, 0.);
    let q0 = [v(0., 0.), v(1., 0.), v(2., 0.), v(1., 0.)];
    let section = CableSection {
        young: 1e8,
        rayleigh_damping: 0.07,
        ..CableSection::with_diameter(0.2)
    };
    let e = CableElement::new(&section, q0).unwrap();
    assert_eq!(*e.section(), section);
    let q = [v(0., 0.), v(1.04, -0.1), v(2.06, 0.03), v(1.03, 0.12)];
    let ends = e.internal_forces(q, [Vec3::ZERO; 4]).unwrap();
    let measures = |q: [Vec3; 4], x: f64| {
        let l = 2.;
        let sum = |n: [f64; 4]| (0..4).fold(Vec3::ZERO, |a, i| a + q[i] * n[i]);
        let r = sum([
            (6. * x * x - 6. * x) / l,
            1. - 4. * x + 3. * x * x,
            (6. * x - 6. * x * x) / l,
            3. * x * x - 2. * x,
        ]);
        let rr = sum([
            (12. * x - 6.) / (l * l),
            (6. * x - 4.) / l,
            (6. - 12. * x) / (l * l),
            (6. * x - 2.) / l,
        ]);
        [r.norm(), r.cross(rr).z / r.norm_squared()]
    };
    let mut worst = 0_f64;
    let n = 400;
    for i in 0..8 {
        let (block, axis) = (i / 2, i % 2);
        let mut work = 0.;
        for k in 0..=n {
            let x = f64::from(k) / f64::from(n);
            let weight = if k == 0 || k == n {
                1.
            } else {
                f64::from(2 + 2 * (k % 2))
            } * 2.
                / f64::from(3 * n);
            let eta = 2. * x - 1.;
            let [force, torque] = e.section_force_torque(eta, q, [Vec3::ZERO; 2]).unwrap();
            let (_, rotation) = e.section_frame(eta, q).unwrap();
            let h = 1e-6;
            let at = |step: f64| {
                let mut p = q;
                p[block][axis] += step;
                measures(p, x)
            };
            let ([s1, t1], [s0, t0]) = (at(h), at(-h));
            let moment = rotation.rotate(torque).z;
            work += weight * (force.x * (s1 - s0) + moment * (t1 - t0)) / (2. * h);
        }
        worst = worst.max((ends[3 * block + axis] + work).abs());
    }
    let scale = ends.iter().fold(0_f64, |m, f| m.max(f.abs()));
    // Measured 8.5e-7: the element integrates the bending with three points.
    println!("cable virtual work: {:e}", worst / scale);
    assert!(worst / scale < 1e-6, "{:e}", worst / scale);
}

#[test]
fn invalid_input_is_refused() {
    let rows = rows();
    let x0 = &rows[&(3833, 0)][0];
    let e = solid(3833, x0);
    let nan = f64::NAN;
    assert!(e.section_frame(&x0[1..], [0.; 3]).is_err());
    assert!(e.section_frame(x0, [nan, 0., 0.]).is_err());
    assert!(e.section_frame(&[0.; 72], [0.; 3]).is_err());
    assert!(e.section_frame(&[1e300; 72], [0.; 3]).is_err());
    let quirky = e.clone().with_compiled_quirks(true);
    for e in [&e, &quirky] {
        assert!(e
            .section_displacement(&x0[1..], [0.; 3], [[0.; 3]; 2])
            .is_err());
        assert!(e
            .section_displacement(x0, [0., nan, 0.], [[0.; 3]; 2])
            .is_err());
    }
    // The lengths of the 3833 are set once; the 3443 takes them at its creation.
    assert!(e.with_lengths(&[1., 1.]).is_err());
    assert!(solid(3443, &rows[&(3443, 0)][0])
        .with_lengths(&[1.])
        .is_err());
    let beam = MaterialBeamAncf::isotropic(1000., 2e6, 0.3, 0.8, 0.9).unwrap();
    let x0 = &rows[&(3333, 0)][0];
    let new = || beam_ancf_3333::new(x0, [0.1, 0.2], &beam, 0., Method::PreInt).unwrap();
    assert_eq!(new().dimensions(), [0., 0.1, 0.2]);
    for bad in [&[][..], &[0.], &[-1.], &[nan], &[1., 1.]] {
        assert!(new().with_lengths(bad).is_err());
    }

    let x0: [f64; 24] = rows[&(3423, 0)][0].as_slice().try_into().unwrap();
    let e = shell(&x0);
    let mut bad = x0;
    bad[5] = nan;
    assert!(e.section_point(&bad, 0., 0.).is_err());
    assert!(e.section_frame(&x0, nan, 0.).is_err());
    assert!(e.section_frame(&[0.; 24], 0., 0.).is_err());
    assert!(e.section_displacement(&bad, 0., 0.).is_err());
    assert!(e.deflection(&bad).is_err());
    assert!(e.deflection(&[1e300; 24]).is_err());
}
