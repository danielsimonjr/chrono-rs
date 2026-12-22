//! Linearized implicit response of a rotated tetrahedron with one free corner.
use chrono_rs::{fea::Mesh, math::Vec3, truss::AnalysisError};

type Step = fn(&mut Mesh, f64) -> Result<(), AnalysisError>;
const METHODS: [(Step, bool); 2] = [
    (Mesh::step_implicit, false),
    (Mesh::step_chrono_implicit, true),
];
const DT: f64 = 1. / 16.;
const ORIGIN: Vec3 = Vec3::new(3., -2., 1.);

fn rotated(rest: f64, bar: bool) -> Mesh {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, p != Vec3::X).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    if bar {
        mesh.add_bar(0, 1, 1., 2., 16., 0.25).unwrap();
    }
    if rest != 1. {
        mesh.set_position(1, Vec3::X * rest).unwrap();
        mesh.relax().unwrap();
    }
    // Rotate 90 degrees around Z. Local axial motion is along world Y.
    let offsets = [Vec3::ZERO, Vec3::Y * rest, -Vec3::X, Vec3::Z];
    mesh.set_positions(&[0, 1, 2, 3].map(|i| (i, ORIGIN + offsets[i])))
        .unwrap();
    mesh.set_corotated(true);
    mesh
}

#[test]
fn implicit_axial_oscillator_uses_rotated_stiffness_and_live_references() {
    for (step, chrono) in METHODS {
        for (rest, bar) in [(1., false), (2., false), (1., true)] {
            let mut mesh = rotated(rest, bar);
            // Setup volume 1/6 and E = 96 give k = 16 N/m and nodal
            // mass 1 kg. Relaxation preserves both. The optional bar
            // doubles both and supplies 4 N s/m of axial damping.
            let (mass, stiffness, damping) = if bar { (2., 32., 4.) } else { (1., 16., 0.) };
            let mut u = 0.125;
            let mut v = -0.25;
            mesh.set_position(1, ORIGIN + Vec3::Y * (rest + u)).unwrap();
            mesh.set_velocity(1, Vec3::Y * v).unwrap();
            for i in 1..=12 {
                // Chrono also includes the incoming viscous force in its residual.
                let incoming = if chrono { damping * v } else { 0. };
                v = (mass * v - DT * (stiffness * u + incoming))
                    / (mass + DT * damping + DT * DT * stiffness);
                u += DT * v;
                step(&mut mesh, DT).unwrap();
                assert_eq!(mesh.time(), f64::from(i) * DT);
                let tip = mesh.node(1).unwrap();
                assert!((tip.velocity - Vec3::Y * v).norm() < 1e-12);
                assert!((tip.position - ORIGIN - Vec3::Y * (rest + u)).norm() < 1e-12);
                assert!((mesh.tetra_corotated(0).unwrap().strain[0] - u).abs() < 1e-12);
            }
        }
    }
}

#[test]
fn toggling_back_to_linear_restores_the_small_strain_impulse() {
    for (step, _) in METHODS {
        let mut mesh = rotated(1., false);
        step(&mut mesh, DT).unwrap();
        let tip = mesh.node(1).unwrap();
        assert_eq!(tip.position, ORIGIN + Vec3::Y);
        assert_eq!(tip.velocity, Vec3::ZERO);
        mesh.set_corotated(false);
        step(&mut mesh, DT).unwrap();
        // The linear model sees -1 strain along X. Its 16 N force
        // acts through the unrotated diagonal 1 + h² × 16.
        let v = Vec3::X * (16. / 17.);
        let tip = mesh.node(1).unwrap();
        assert!((tip.velocity - v).norm() < 1e-13);
        assert!((tip.position - ORIGIN - Vec3::Y - v * DT).norm() < 1e-13);
    }
}

#[test]
fn static_equilibrium_remains_linear_when_corotation_is_enabled() {
    let mut mesh = rotated(1., false);
    mesh.solve_static().unwrap();
    // The rotated supports prescribe an X displacement of -1 m
    // at the Y corner relative to node 0. Canceling XY shear requires
    // the free X corner to move by +Y from its translated reference.
    let tip = mesh.node(1).unwrap();
    assert!((tip.position - ORIGIN - Vec3::X - Vec3::Y).norm() < 1e-13);
    assert_eq!(tip.velocity, Vec3::ZERO);
    assert!(mesh.corotated());
}

#[test]
fn a_step_that_overflows_the_solid_can_be_retried_at_smaller_dt() {
    for (step, _) in METHODS {
        let mut mesh = rotated(1., false);
        step(&mut mesh, DT).unwrap();
        // The implicit speed is -32 / (1 + 16 h²). Over a full step the
        // tip crosses the opposite face; ChElementTetraCorot_4 negates the
        // reflection and continues.
        let mut mirrored = mesh.clone();
        mirrored.set_velocity(1, Vec3::Y * -32.).unwrap();
        step(&mut mirrored, DT).unwrap();
        // An overflowing geometry is rejected.
        mesh.set_velocity(1, Vec3::Y * -1e300).unwrap();
        let mut control = mesh.clone();
        assert!(step(&mut mesh, DT).is_err());
        assert_eq!(mesh.time(), DT);
        assert!(mesh.corotated());
        for id in 0..4 {
            let (a, b) = (mesh.node(id).unwrap(), control.node(id).unwrap());
            assert_eq!(
                (a.position, a.velocity, a.reference),
                (b.position, b.velocity, b.reference)
            );
        }
        for m in [&mut mesh, &mut control] {
            m.set_velocity(1, Vec3::Y * -32.).unwrap();
            step(m, DT / 8.).unwrap();
        }
        let (a, b) = (mesh.node(1).unwrap(), control.node(1).unwrap());
        assert_eq!((a.position, a.velocity), (b.position, b.velocity));
        assert_eq!(mesh.time(), control.time());
    }
}
