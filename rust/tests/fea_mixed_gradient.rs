//! ChLoadNodeXYZBodySpring on ChNodeFEAxyzD nodes of an ANCF 3423 shell and a free ChBody in the mixed mesh of
//! `fea::step`, in a ChLoadContainer of a ChSystemSMC without gravity stepped by ChTimestepperEulerImplicitLinearized
//! with ChSolverSparseLU (src/tests/rust/fea-mixed-gradient.sh).
//!
//! `ChLoadNodeXYZBody::ComputeQ` writes the opposite force and the torque at the fixed rows 3 and 6 of the load
//! (ChLoadsNodeXYZ.cpp:220-224): on a node with a slope these are the slope rows of the node and the position rows of
//! the body. It also reads the body pose at offset 3 of the state (ChLoadsNodeXYZ.cpp:192-193), the slope of the
//! node, in every update (ChLoad.cpp:39-45). That compiled result is not ported and `compiled_quirks` is refused on
//! such a node; the table shows the defect, whose body turns free of the spring torque. The port gives the body its
//! force and torque, checked in closed form. With a stiffness of 300 N/m the compiled steps diverge to NaN within 9
//! steps, so the table uses 0.03 N/m.
use chrono_rs::{
    fea::step::{Element, Mesh},
    shell_ancf,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-mixed-gradient.csv");
const CLOSED_FORM_TOL: f64 = 1e-14;

const MASS: f64 = 2.;
const INERTIA: [f64; 3] = [0.02, 0.03, 0.04];

/// The mesh of the table: the shell on nodes 0-3 (0 and 3 fixed) and the body as node 4, with the body angular
/// velocity `spin` (local, rad/s) in place of the recorded one when given.
fn build(rows: &[Vec<f64>], spin: Option<[f64; 3]>) -> Mesh {
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    for r in rows.iter().filter(|r| r[0] == 1.) {
        let id = if r[2] == 4. {
            let (x, w) = (&r[3..10], &r[10..16]);
            let b = mesh
                .add_rotation_node(
                    [x[0], x[1], x[2]],
                    [x[3], x[4], x[5], x[6]],
                    [w[0], w[1], w[2]],
                    spin.unwrap_or([w[3], w[4], w[5]]),
                    false,
                )
                .unwrap();
            let [a, b2, c] = INERTIA;
            mesh.set_node_mass(b, MASS, [[a, 0., 0.], [0., b2, 0.], [0., 0., c]])
                .unwrap();
            b
        } else {
            mesh.add_node(&r[3..9], &r[9..15], [0., 3.].contains(&r[1]))
                .unwrap()
        };
        assert_eq!(id, r[1] as usize);
    }
    let layer = shell_ancf::Layer {
        thickness: 0.01,
        angle: 0.,
        material: shell_ancf::Material::isotropic(500., 1e6, 0.3).unwrap(),
    };
    let reference: [f64; 24] = mesh.gather(&[0, 1, 2, 3]).unwrap().try_into().unwrap();
    let shell = shell_ancf::Element::new(&reference, 0.3, 0.3, &[layer], 0.01).unwrap();
    mesh.add_element(&[0, 1, 2, 3], Element::ShellAncf(Box::new(shell)))
        .unwrap();
    mesh
}

fn add_springs(mesh: &mut Mesh, stiff: bool, compiled_quirks: bool) {
    assert_eq!(
        mesh.add_node_body_spring(2, 4, None, [0.03, 0.001, 0.1], stiff, compiled_quirks),
        Ok(0)
    );
    assert_eq!(
        mesh.add_node_body_spring(
            1,
            4,
            Some([0.05, -0.02, 0.01]),
            [0.02, 0.0005, 0.05],
            stiff,
            compiled_quirks
        ),
        Ok(1)
    );
}

fn largest(got: &[f64], want: &[f64]) -> f64 {
    assert_eq!(got.len(), want.len());
    got.iter()
        .zip(want)
        .map(|(a, b)| (a - b).abs())
        .fold(0., f64::max)
}

/// In the compiled table the spring torque never reaches the rotation rows of the body (it lands on its position
/// rows): the body turns as a free rigid body. The mesh with the body alone, from the same state, gives the same
/// rotation and angular velocity; the documented rows turn the body away from them. Tolerance, declared before the
/// comparison: 1e-12 (rad/s and quaternion), the rounding of 40 decoupled steps.
#[test]
fn the_compiled_body_turns_free_of_the_spring_torque() {
    let rows = csv::rows(FIXTURE);
    let body = rows.iter().find(|r| r[0] == 1. && r[2] == 4.).unwrap();
    let mut alone = Mesh::new_mixed([0.; 3]).unwrap();
    let (x, w) = (&body[3..10], &body[10..16]);
    let b = alone
        .add_rotation_node(
            [x[0], x[1], x[2]],
            [x[3], x[4], x[5], x[6]],
            [w[0], w[1], w[2]],
            [w[3], w[4], w[5]],
            false,
        )
        .unwrap();
    let [i1, i2, i3] = INERTIA;
    alone
        .set_node_mass(b, MASS, [[i1, 0., 0.], [0., i2, 0.], [0., 0., i3]])
        .unwrap();
    let mut documented = build(&rows, None);
    add_springs(&mut documented, false, false);
    let (mut free, mut departed) = (0f64, 0f64);
    for step in 1..=40 {
        alone.step_chrono_implicit(1e-3).unwrap();
        documented.step_chrono_implicit(1e-3).unwrap();
        let record = rows
            .iter()
            .find(|r| r[0] == 2. && r[1] == step as f64)
            .unwrap();
        let (q, w) = (&record[54..58], &record[61..64]);
        let (xa, va) = alone.node(0).unwrap();
        free = free.max(largest(&xa[3..7], q)).max(largest(&va[3..6], w));
        let (xd, vd) = documented.node(4).unwrap();
        departed = departed
            .max(largest(&xd[3..7], q))
            .max(largest(&vd[3..6], w));
    }
    println!("free body {free:e}, documented rows {departed:e}");
    assert!(free < 1e-12, "{free:e}");
    assert!(departed > 1e-4, "{departed:e}");
}

/// Without a spin the body has no gyroscopic torque, and nothing else couples it to the mesh: one step changes its
/// velocity by `dt (-F) / m` and its local angular velocity by `dt J⁻¹ (-T)`, with the world force `F` on the node and
/// the local torque `T = Rᵀ ((p_application - p_body) × F)` of each spring.
#[test]
fn the_body_receives_the_force_and_torque_of_a_node_with_a_slope() {
    let rows = csv::rows(FIXTURE);
    let dt = 1e-3;
    {
        let mut mesh = build(&rows, Some([0.; 3]));
        add_springs(&mut mesh, false, false);
        let (x0, v0) = mesh.node(4).unwrap();
        let (x0, v0) = (x0.to_vec(), v0.to_vec());
        let q = chrono_rs::math::Quat::new(x0[3], x0[4], x0[5], x0[6]);
        let p_body = chrono_rs::math::Vec3::new(x0[0], x0[1], x0[2]);
        let applications = [mesh.node(2).unwrap().0.to_vec(), {
            let a = q.rotate(chrono_rs::math::Vec3::new(0.05, -0.02, 0.01)) + p_body;
            vec![a.x, a.y, a.z]
        }];
        mesh.step_chrono_implicit(dt).unwrap();
        let (mut force, mut torque) = (chrono_rs::math::Vec3::ZERO, chrono_rs::math::Vec3::ZERO);
        for (load, p) in applications.iter().enumerate() {
            let (f, _) = mesh.body_load_output(load).unwrap();
            let f = q.rotate(chrono_rs::math::Vec3::new(f[0], f[1], f[2]));
            let arm = chrono_rs::math::Vec3::new(p[0], p[1], p[2]) - p_body;
            force += f;
            torque += q.conjugate().rotate(arm.cross(f));
        }
        assert!(force.norm() > 1e-3 && torque.norm() > 1e-4);
        let (_, v1) = mesh.node(4).unwrap();
        let (dv, dw) = (-force, -torque);
        for k in 0..3 {
            let expected_v = v0[k] + dt * [dv.x, dv.y, dv.z][k] / MASS;
            let expected_w = v0[3 + k] + dt * [dw.x, dw.y, dw.z][k] / INERTIA[k];
            assert!((v1[k] - expected_v).abs() < CLOSED_FORM_TOL, "v{k}");
            assert!((v1[3 + k] - expected_w).abs() < CLOSED_FORM_TOL, "w{k}");
        }
    }
}

/// A stiff spring on a node with a slope adds a Jacobian, whose slope columns vanish. The compiled load, which reads
/// the slope as the body position, is refused with the mesh unchanged, stiff or not.
#[test]
fn a_stiff_spring_on_a_slope_node_steps_and_the_compiled_load_is_refused() {
    let rows = csv::rows(FIXTURE);
    // The documented rows stay stable with the stiffness that makes the compiled steps diverge. The application point
    // lies off the node: at zero length the direction of ChVector3::Normalize jumps and so do the differences.
    let strong = |stiff: bool| {
        let mut mesh = build(&rows, None);
        assert_eq!(
            mesh.add_node_body_spring(2, 4, Some([-0.2, -0.1, 0.]), [300., 2., 0.1], stiff, false),
            Ok(0)
        );
        mesh
    };
    let (mut soft, mut stiff) = (strong(false), strong(true));
    for _ in 0..5 {
        soft.step_chrono_implicit(1e-3).unwrap();
        stiff.step_chrono_implicit(1e-3).unwrap();
    }
    let gap = largest(soft.node(4).unwrap().1, stiff.node(4).unwrap().1);
    assert!(gap.is_finite() && gap > 1e-6, "{gap:e}");
    let mut mesh = build(&rows, None);
    for stiff in [false, true] {
        assert!(mesh
            .add_node_body_spring(2, 4, None, [0.03, 0.001, 0.1], stiff, true)
            .is_err());
    }
    assert_eq!(mesh.body_load_output(0), None);
    // On an xyz-only mesh the compiled rows are the default rows, stiff or not: nothing is refused there.
    let mut mesh = Mesh::new_mixed([0.; 3]).unwrap();
    let node = mesh.add_node(&[0.1, 0., 0.], &[0.; 3], false).unwrap();
    let body = mesh
        .add_rotation_node([0.; 3], [1., 0., 0., 0.], [0.; 3], [0.; 3], false)
        .unwrap();
    assert_eq!(
        mesh.add_node_body_spring(node, body, None, [1., 0., 0.], true, true),
        Ok(0)
    );
    // Neither a rotation node nor a node of the wrong size may carry the spring.
    assert!(mesh
        .add_node_body_spring(body, body, None, [1., 0., 0.], false, false)
        .is_err());
}
