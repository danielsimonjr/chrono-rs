//! The damping Jacobian in the linearized implicit Euler step of the mixed mesh (`Mesh::step_chrono_implicit`, as
//! ChTimestepperEulerImplicitLinearized with ChSolverSparseLU): the body, tetrahedron and three
//! ChLoadNodeXYZBodySpring of fea-mixed-loads.csv (no bushings), the second spring of 300 N/m, 2 N s/m and rest
//! length 0.1 m stiff or not, over 60 ms in steps of 1 ms and of 0.1 ms (src/tests/rust/fea-linearized-damping.sh).
//! The initial states are those of fea-mixed-loads.csv.
//!
//! The compiled step solves `[M + dt R + dt² K] v₁ = M v₀ + dt f` (ChTimestepperImplicit.cpp:565-583), whose `f`
//! holds the damping force at `v₀` already, so a force with a damping Jacobian `R` is damped twice: the stiff and the
//! plain spring differ by 0.80 m/s at 1 ms and still by 0.75 m/s at 0.1 ms. The replays set
//! `Mesh::set_compiled_quirks`. By default the mesh adds `dt R v₀`, the first Newton iteration of implicit Euler that
//! the class documents, and the difference then falls with the step.
//!
//! Tolerances, declared before the comparison, on the states (m, m/s, rad/s, quaternion): 1e-11 for the plain runs
//! (largest error 1.3e-13), 3e-7 for the stiff ones (largest error 1.1e-7). The stiff spring enters through backward
//! differences of Q with increments of 1e-8, which magnify each last bit of Q by 1e8. Its force of about 40 N (four
//! times that of fea-mixed-loads.csv, whose tolerance is 2e-8) makes the step-1 error 8.4e-9, and the 60 steps carry
//! it to 1.1e-7.
use chrono_rs::{
    fea::step::{CorotTetra, Element, Mesh},
    math::Vec3,
    tetra::Rayleigh,
};

#[path = "common/csv.rs"]
mod csv;

const FIXTURE: &str = include_str!("fea-linearized-damping.csv");
const INITIAL: &str = include_str!("fea-mixed-loads.csv");
const PLAIN_TOL: f64 = 1e-11;
const STIFF_TOL: f64 = 3e-7;

fn build(stiff: bool) -> Mesh {
    let mut mesh = Mesh::new_mixed([0., 0., -9.81]).unwrap();
    mesh.set_compiled_quirks(true);
    for r in csv::rows(INITIAL)
        .iter()
        .filter(|r| r[0] == 1. && r[1] < 5.)
    {
        let id = if r[2] == 4. {
            let (x, w) = (&r[3..10], &r[10..16]);
            mesh.add_rotation_node(
                [x[0], x[1], x[2]],
                [x[3], x[4], x[5], x[6]],
                [w[0], w[1], w[2]],
                [w[3], w[4], w[5]],
                false,
            )
        } else {
            mesh.add_node(&r[3..6], &r[6..9], false)
        }
        .unwrap();
        assert_eq!(id, r[1] as usize);
    }
    mesh.set_node_mass(0, 2., [[0.02, 0., 0.], [0., 0.03, 0.], [0., 0., 0.04]])
        .unwrap();
    let tet = [
        Vec3::new(-0.1, -0.1, 0.),
        Vec3::new(0.1, -0.1, 0.),
        Vec3::new(-0.1, 0.1, 0.),
        Vec3::new(0., 0., 0.1),
    ];
    let damping = Rayleigh {
        alpha: 0.1,
        beta: 0.001,
    };
    let tetra = CorotTetra::new(tet, 1000., 2e6, 0.3, damping).unwrap();
    mesh.add_element(&[1, 2, 3, 4], Element::Tetra(Box::new(tetra)))
        .unwrap();
    let at = [[-0.1, -0.1, 0.], [0.1, -0.1, 0.], [-0.1, 0.1, 0.]];
    let coefficients = [[200., 1., 0.25], [300., 2., 0.1], [400., 3., 0.31]];
    for i in 0..3 {
        mesh.add_node_body_spring(
            1 + i,
            0,
            Some(at[i]),
            coefficients[i],
            i == 1 && stiff,
            false,
        )
        .unwrap();
    }
    mesh
}

fn state(mesh: &Mesh) -> Vec<f64> {
    (0..5)
        .flat_map(|n| {
            let (x, v) = mesh.node(n).unwrap();
            x.iter().chain(v).copied().collect::<Vec<_>>()
        })
        .collect()
}

/// Run `run` of the table (0 stiff 1 ms, 1 plain 1 ms, 2 stiff 0.1 ms, 3 plain 0.1 ms) and return the largest error
/// against its rows and the final state.
fn replay(run: usize, rows: &[Vec<f64>]) -> (f64, Vec<f64>) {
    let mut mesh = build(run.is_multiple_of(2));
    let (dt, steps, every) = if run < 2 {
        (1e-3, 60usize, 1usize)
    } else {
        (1e-4, 600, 10)
    };
    let expected: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == run as f64).collect();
    assert_eq!(expected.len(), 60);
    let mut worst = 0f64;
    for step in 1..=steps {
        mesh.step_chrono_implicit(dt).unwrap();
        if step.is_multiple_of(every) {
            let r = expected[step / every - 1];
            assert_eq!(r[1], step as f64);
            for (a, b) in state(&mesh).iter().zip(&r[3..]) {
                worst = worst.max((a - b).abs());
            }
        }
    }
    (worst, state(&mesh))
}

fn largest_difference(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).fold(0f64, |m, (p, q)| m.max((p - q).abs()))
}

#[test]
fn the_compiled_steps_replay_at_both_step_sizes() {
    let rows = csv::rows(FIXTURE);
    let runs: Vec<(f64, Vec<f64>)> = (0..4).map(|run| replay(run, &rows)).collect();
    for (run, (worst, _)) in runs.iter().enumerate() {
        println!("run {run}: largest error {worst:e}");
        let tolerance = if run.is_multiple_of(2) {
            STIFF_TOL
        } else {
            PLAIN_TOL
        };
        assert!(*worst <= tolerance, "{run} {worst:e}");
    }
    // The compiled stiff and plain springs do not approach each other as the step falls, in Chrono and here.
    for (stiff, plain) in [(0, 1), (2, 3)] {
        let rust = largest_difference(&runs[stiff].1, &runs[plain].1);
        let last = |run: usize| rows.iter().rfind(|r| r[0] == run as f64).unwrap()[3..].to_vec();
        let chrono = largest_difference(&last(stiff), &last(plain));
        println!("stiff - plain after 60 ms: {chrono:e} (Chrono), {rust:e}");
        assert!(
            chrono > 0.7 && (rust - chrono).abs() < 1e-7,
            "{chrono} {rust}"
        );
    }
}

/// By default (`dt R v₀` added), the stiff spring is the plain one with its Jacobians: the difference falls as the
/// step (first order), by a factor of 10 for each tenth of the step.
#[test]
fn consistent_damping_converges_to_the_plain_spring() {
    let mut previous = f64::INFINITY;
    for (dt, steps) in [(1e-3, 60), (1e-4, 600), (1e-5, 6000)] {
        let run = |stiff| {
            let mut mesh = build(stiff);
            mesh.set_compiled_quirks(false);
            assert!(!Mesh::new_mixed([0.; 3]).unwrap().compiled_quirks());
            for _ in 0..steps {
                mesh.step_chrono_implicit(dt).unwrap();
            }
            state(&mesh)
        };
        let difference = largest_difference(&run(true), &run(false));
        println!("dt {dt:e}: stiff - plain {difference:e}");
        assert!(
            difference * 8. < previous && difference < 200. * dt,
            "{dt} {difference}"
        );
        previous = difference;
    }
}

/// The compiled quirks replay the steps; off (the default), the step also corrects the Rayleigh damping of the
/// tetrahedron, whose Jacobian the step holds too, by less than the stiff spring.
#[test]
fn the_option_also_corrects_the_rayleigh_damping() {
    let rows = csv::rows(FIXTURE);
    let mut plain = build(false);
    plain.set_compiled_quirks(false);
    let mut compiled = build(false);
    for _ in 0..60 {
        plain.step_chrono_implicit(1e-3).unwrap();
        compiled.step_chrono_implicit(1e-3).unwrap();
    }
    let moved = largest_difference(&state(&plain), &state(&compiled));
    let last = rows.iter().rfind(|r| r[0] == 1.).unwrap()[3..].to_vec();
    assert!(largest_difference(&state(&compiled), &last) <= PLAIN_TOL);
    assert!(moved > 0. && moved < 0.1, "{moved}");
}
