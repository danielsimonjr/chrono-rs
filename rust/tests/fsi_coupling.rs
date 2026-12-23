//! Replays fsi-coupling.csv: steps of `ChFsiSystem::DoStepDynamics` compiled from the REAL
//! ChFsiSystem.cpp, ChFsiInterface.cpp and ChFsiFluidSystem.cpp on the host
//! (src/tests/rust/fsi-coupling.sh) with two free bodies of a ChSystemNSC under gravity and a stub
//! fluid, against `fsi::FsiSystem` with the same stub and two bodies of a `physics::System`. The
//! stub computes, at the end of each fluid step, from the last body states that it received,
//! the force -(k r + c v + m_a a)(1 + t) and the torque -(k_r w + m_r alpha) + t r x (0.3, -0.2,
//! 0.1) in absolute axes, so the replay checks which body state each fluid step sees (the
//! exchange order of the CONCURRENT and SEQUENTIAL schemes, the frames of the angular
//! quantities), which load each multibody step applies (the force accumulator of
//! `LoadSolidForces`), and the sub-steps of `AdvanceCFD` and `AdvanceMBS`: cases 0 and 1 take one
//! step of each phase per coupling step, cases 2 and 3 cut steps of 4e-4 s (fluid) and 3e-4 s
//! (multibody) at the end of a coupling step of 1e-3 s, and case 3 takes one coupling step of
//! 2e-10 s, below 1e-6 of both step sizes, in which neither phase advances; case 4 takes one of
//! 3.5e-10 s with a fluid step of 3e-4 s and a multibody step of 4e-4 s, in which only the fluid
//! advances. Case 5 has a fluid step of 5e-7 s, below the smallest step of `AdvanceCFD` (1e-6 s),
//! so the fluid takes 100 steps per coupling step of 1e-4 s.
//!
//! Tolerance, declared before the comparison: |value - reference| at most 1e-11 max(1,
//! |reference|) for the body states, accelerations, accumulated loads and the fluid clock; the
//! fluid step counts are exact. The multibody step of the port follows the Euler implicit
//! linearized step of ChSystemNSC, whose free-body update rounds differently (measured largest
//! difference printed).
use chrono_rs::{
    fsi::{CouplingScheme, Error, FluidPhase, FsiSystem},
    math::{Quat, Vec3},
    physics::{Body, System},
    sph::run::BodyState,
};

const TOLERANCE: f64 = 1e-11;

/// The stub fluid of fsi-coupling.sh.
#[derive(Clone, Debug, PartialEq)]
struct Stub {
    states: Vec<BodyState>,
    loads: Vec<(Vec3, Vec3)>,
    time: f64,
    frames: usize,
}

const ANCHOR: [Vec3; 2] = [Vec3::new(0.1, -0.2, 0.25), Vec3::new(-0.3, 0.1, 0.5)];

impl FluidPhase for Stub {
    fn num_bodies(&self) -> usize {
        self.states.len()
    }

    fn load_solid_state(&mut self, i: usize, state: BodyState) -> bool {
        match self.states.get_mut(i) {
            Some(s) => {
                *s = state;
                true
            }
            None => false,
        }
    }

    fn do_step(&mut self, h: f64) -> Result<(), Error> {
        let t = self.time + h;
        let (k, c, ma, kr, mr) = (50., 3., 0.2, 0.07, 0.002);
        for (i, s) in self.states.iter().enumerate() {
            // The stub reads the angular quantities in absolute axes, as FsiBodyState holds them.
            let w = s.orientation.rotate(s.angular_velocity);
            let alpha = s.orientation.rotate(s.angular_acceleration);
            let r = s.position - ANCHOR[i];
            self.loads[i] = (
                -(r * k + s.velocity * c + s.acceleration * ma) * (1. + t),
                -(w * kr + alpha * mr) + r.cross(Vec3::new(0.3, -0.2, 0.1)) * t,
            );
        }
        self.time += h;
        self.frames += 1;
        Ok(())
    }

    fn solid_load(&self, i: usize) -> Option<(Vec3, Vec3)> {
        self.loads.get(i).copied()
    }
}

fn read() -> Vec<Vec<f64>> {
    let text = include_str!("fsi-coupling.csv");
    text.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

struct Check {
    largest: f64,
}

impl Check {
    fn close(&mut self, got: f64, expected: f64, what: &str) {
        let error = (got - expected).abs();
        assert!(
            error <= TOLERANCE * expected.abs().max(1.),
            "{what}: {got} against {expected}"
        );
        self.largest = self.largest.max(error);
    }

    fn close3(&mut self, got: Vec3, expected: &[f64], what: &str) {
        for (k, (g, e)) in [got.x, got.y, got.z].iter().zip(expected).enumerate() {
            self.close(*g, *e, &format!("{what}[{k}]"));
        }
    }
}

/// The cases of fsi-coupling.sh: scheme, fluid step, multibody step, coupling step, steps and
/// the short step in place of step 5.
const CASES: [(CouplingScheme, f64, f64, f64, usize, f64); 6] = [
    (CouplingScheme::Concurrent, 1e-3, 1e-3, 1e-3, 20, 0.),
    (CouplingScheme::Sequential, 1e-3, 1e-3, 1e-3, 20, 0.),
    (CouplingScheme::Concurrent, 4e-4, 3e-4, 1e-3, 20, 0.),
    (CouplingScheme::Sequential, 4e-4, 3e-4, 1e-3, 20, 2e-10),
    (CouplingScheme::Sequential, 3e-4, 4e-4, 1e-3, 20, 3.5e-10),
    (CouplingScheme::Concurrent, 5e-7, 1e-4, 1e-4, 20, 0.),
];

fn replay(case: usize) -> f64 {
    let rows: Vec<Vec<f64>> = read().into_iter().filter(|r| r[0] == case as f64).collect();
    let (scheme, step_cfd, step_mbd, h, steps, short) = CASES[case];
    assert_eq!(rows.len(), 2 * (steps + 1), "rows of case {case}");
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    let masses = [2., 3.5];
    let inertia = [Vec3::new(0.02, 0.03, 0.04), Vec3::new(0.05, 0.04, 0.06)];
    for i in 0..2 {
        let r = &rows[i];
        let mut b = Body::new(masses[i], v3(&r[4..7])).unwrap();
        b.inertia = inertia[i];
        b.orientation = Quat::new(r[7], r[8], r[9], r[10]);
        b.velocity = v3(&r[11..14]);
        b.angular_velocity = v3(&r[14..17]);
        system.add_body(b);
    }
    let stub = Stub {
        states: vec![BodyState::default(); 2],
        loads: vec![(Vec3::ZERO, Vec3::ZERO); 2],
        time: 0.,
        frames: 0,
    };
    let mut fsi = FsiSystem::new(stub, &mut system, &[0, 1], step_cfd).unwrap();
    fsi.set_coupling_scheme(scheme);
    assert!(fsi.set_step_size_mbd(step_mbd));
    let mut check = Check { largest: 0. };
    for (k, pair) in rows.chunks(2).enumerate() {
        if k > 0 {
            let dt = if short > 0. && k == 5 { short } else { h };
            fsi.step(&mut system, dt).unwrap();
        }
        for (i, r) in pair.iter().enumerate() {
            assert_eq!((r[1], r[2]), (k as f64, i as f64));
            let what = format!("case {case} step {k} body {i}");
            let b = system.body(i).unwrap();
            check.close(fsi.time(), r[3], &format!("{what} time"));
            check.close3(b.position, &r[4..7], &format!("{what} position"));
            let q = b.orientation;
            for (n, (g, e)) in [q.w, q.x, q.y, q.z].iter().zip(&r[7..11]).enumerate() {
                check.close(*g, *e, &format!("{what} rotation[{n}]"));
            }
            check.close3(b.velocity, &r[11..14], &format!("{what} velocity"));
            check.close3(
                b.angular_velocity,
                &r[14..17],
                &format!("{what} angular velocity"),
            );
            check.close3(b.acceleration, &r[17..20], &format!("{what} acceleration"));
            check.close3(
                b.angular_acceleration,
                &r[20..23],
                &format!("{what} angular acceleration"),
            );
            let acc = b.accumulator(0).unwrap();
            check.close3(acc.force, &r[23..26], &format!("{what} force"));
            check.close3(acc.torque, &r[26..29], &format!("{what} torque"));
            check.close(fsi.fluid().time, r[29], &format!("{what} fluid time"));
            assert_eq!(fsi.fluid().frames as f64, r[30], "{what} fluid steps");
        }
    }
    println!("case {case}: largest difference {}", check.largest);
    check.largest
}

#[test]
fn concurrent_coupling_matches_the_reference() {
    replay(0);
}

#[test]
fn sequential_coupling_matches_the_reference() {
    replay(1);
}

#[test]
fn concurrent_substeps_match_the_reference() {
    replay(2);
}

#[test]
fn sequential_substeps_and_a_short_step_match_the_reference() {
    replay(3);
}

#[test]
fn a_step_that_only_the_fluid_takes_matches_the_reference() {
    replay(4);
}

#[test]
fn a_fluid_step_below_the_smallest_step_is_raised() {
    replay(5);
}
