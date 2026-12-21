//! Rayleigh damping of a tetrahedron with one free axial degree of freedom.
use chrono_rs::{
    fea::{ExplicitMethod, Mesh},
    math::Vec3,
    tetra::Rayleigh,
};

const LAW: Rayleigh = Rayleigh {
    alpha: 0.5,
    beta: 0.02,
};
const DT: f64 = 1. / 32.;
const K: f64 = 16.;
// Volume 1/6, density 48, E = 96 and Poisson ratio zero give a 2 kg
// nodal share and 16 N/m axial stiffness. Only this element enters C.
const C: f64 = 0.5 * 2. + 0.02 * K;
const U0: f64 = 0.125;
const V0: f64 = -0.25;

fn oscillator(rotated: bool, point_mass: f64) -> (Mesh, Vec3) {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, p != Vec3::X).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 48., 96., 0.).unwrap();
    mesh.set_point_mass(1, point_mass).unwrap();
    mesh.set_corotated(rotated);
    let (axis, transverse) = if rotated {
        (Vec3::Y, -Vec3::X)
    } else {
        (Vec3::X, Vec3::Y)
    };
    mesh.set_positions(&[(1, axis * (1. + U0)), (2, transverse)])
        .unwrap();
    mesh.set_velocity(1, axis * V0).unwrap();
    assert_eq!(mesh.tetra_damping_forces(0).unwrap(), [Vec3::ZERO; 4]);
    mesh.set_tetra_damping(0, LAW).unwrap();
    (mesh, axis)
}

fn check(mesh: &Mesh, axis: Vec3, u: f64, v: f64) {
    let tip = mesh.node(1).unwrap();
    assert!((tip.position - axis * (1. + u)).norm() < 1e-12);
    assert!((tip.velocity - axis * v).norm() < 1e-12);
    let expected = [LAW.beta * K * v, -C * v, 0., 0.];
    for (force, value) in mesh
        .tetra_damping_forces(0)
        .unwrap()
        .into_iter()
        .zip(expected)
    {
        assert!((force - axis * value).norm() < 1e-12);
    }
}

#[test]
fn explicit_stages_apply_element_damping_with_the_full_nodal_inertia() {
    for (method, order) in [
        (ExplicitMethod::SemiImplicit, 1),
        (ExplicitMethod::Euler, 1),
        (ExplicitMethod::Heun, 2),
        (ExplicitMethod::RungeKutta, 4),
    ] {
        for rotated in [false, true] {
            for point in [0., 3.] {
                let (mut mesh, axis) = oscillator(rotated, point);
                let (mut u, mut v) = (U0, V0);
                for _ in 0..8 {
                    // For a constant linear system these Runge-Kutta methods
                    // apply the Taylor polynomial through the indicated order.
                    let (mut du, mut dv) = (u, v);
                    let old_u = u;
                    for n in 1..=order {
                        let h = DT / f64::from(n);
                        (du, dv) = (h * dv, -h * (K * du + C * dv) / (2. + point));
                        u += du;
                        v += dv;
                    }
                    if method == ExplicitMethod::SemiImplicit {
                        u = old_u + DT * v;
                    }
                    mesh.step_with(DT, method).unwrap();
                    check(&mesh, axis, u, v);
                }
            }
        }
    }
}

#[test]
fn implicit_methods_include_the_damping_tangent_and_distinct_residuals() {
    for rotated in [false, true] {
        for chrono in [false, true] {
            let (mut mesh, axis) = oscillator(rotated, 3.);
            let mass = 5.;
            let (mut u, mut v) = (U0, V0);
            for _ in 0..8 {
                let incoming = if chrono { C * v } else { 0. };
                v = (mass * v - DT * (K * u + incoming)) / (mass + DT * C + DT * DT * K);
                u += DT * v;
                if chrono {
                    mesh.step_chrono_implicit(DT).unwrap();
                } else {
                    mesh.step_implicit(DT).unwrap();
                }
                check(&mesh, axis, u, v);
            }
        }
    }
}

#[test]
fn changing_the_frame_rotates_stiffness_damping_and_excludes_point_mass() {
    let (mut mesh, axis) = oscillator(true, 0.);
    check(&mesh, axis, U0, V0);
    let original = mesh.tetra_damping_forces(0).unwrap();
    mesh.set_point_mass(1, 100.).unwrap();
    assert_eq!(mesh.tetra_damping_forces(0).unwrap(), original);
    mesh.set_corotated(false);
    // In the reference frame, Y motion of the X corner produces XY
    // shear. The stiffness contribution per axis is beta × 8 × v.
    let shear = LAW.beta * 8. * V0;
    let expected = [
        (Vec3::X + Vec3::Y) * shear,
        -Vec3::Y * (shear + LAW.alpha * 2. * V0),
        -Vec3::X * shear,
        Vec3::ZERO,
    ];
    for (force, target) in mesh
        .tetra_damping_forces(0)
        .unwrap()
        .into_iter()
        .zip(expected)
    {
        assert!((force - target).norm() < 1e-13);
    }
    mesh.set_corotated(true);
    assert_eq!(mesh.tetra_damping_forces(0).unwrap(), original);
    mesh.set_tetra_damping(0, Rayleigh::default()).unwrap();
    assert_eq!(mesh.tetra_damping_forces(0).unwrap(), [Vec3::ZERO; 4]);
}

#[test]
fn rejected_coefficients_and_unknown_elements_preserve_the_active_law() {
    let (mut mesh, axis) = oscillator(true, 3.);
    let mut control = mesh.clone();
    for id in [1, usize::MAX] {
        assert!(mesh.tetra_damping_forces(id).is_err());
        assert!(mesh.set_tetra_damping(id, LAW).is_err());
    }
    for invalid in [-1., f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
        for law in [
            Rayleigh {
                alpha: invalid,
                ..LAW
            },
            Rayleigh {
                beta: invalid,
                ..LAW
            },
        ] {
            assert!(mesh.set_tetra_damping(0, law).is_err());
            check(&mesh, axis, U0, V0);
        }
    }
    mesh.step_chrono_implicit(DT).unwrap();
    control.step_chrono_implicit(DT).unwrap();
    let (a, b) = (mesh.node(1).unwrap(), control.node(1).unwrap());
    assert_eq!((a.position, a.velocity), (b.position, b.velocity));
}
