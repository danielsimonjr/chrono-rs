//! Replays sph-kernels.csv, the host build of the upstream functions of
//! SphGeneral.cuh (src/tests/rust/sph-kernels.sh, 64-bit Real).
//!
//! Tolerance, declared before the comparison: |value - reference| is at most
//! 1e-12 max(1, |reference|). The code follows the operation order of the C++
//! functions, so only the last digit of pow() can differ. The gradients grow
//! with h^-5, which the relative part covers. Integer results are exact.
use chrono_rs::{
    math::Vec3,
    sph::{
        self,
        grid::{self, Grid},
        Eos, Kernel,
    },
};

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{vec3, Replay};

const TOLERANCE: f64 = 1e-12;
static REPLAY: Replay = Replay::new(TOLERANCE);
const KERNELS: [Kernel; 4] = [
    Kernel::Quadratic,
    Kernel::CubicSpline,
    Kernel::QuinticSpline,
    Kernel::Wendland,
];
const EOS: [Eos; 2] = [Eos::Tait, Eos::Isothermal];

fn rows() -> Vec<Vec<f64>> {
    replay::rows(include_str!("sph-kernels.csv"))
}

fn close(actual: f64, expected: f64, what: &str) {
    REPLAY.close(actual, expected, what);
}

#[test]
fn replays_every_reference_row() {
    let mut counts = [0usize; 16];
    for row in rows() {
        let tag = row[0] as usize;
        counts[tag] += 1;
        let v = &row[1..];
        let what = format!("{row:?}");
        match tag {
            1 => close(KERNELS[v[0] as usize].value(v[2], v[1]), v[3], &what),
            2 => {
                let g = KERNELS[v[0] as usize].gradient(vec3(&v[2..5]), v[1]);
                for (a, b) in [g.x, g.y, g.z].into_iter().zip(&v[5..8]) {
                    close(a, *b, &what);
                }
            }
            3 => close(
                EOS[v[0] as usize].pressure(v[4], v[1], v[2], v[3]),
                v[5],
                &what,
            ),
            4 => close(
                EOS[v[0] as usize].density(v[4], v[1], v[2], v[3]),
                v[5],
                &what,
            ),
            5 => close(sph::ferrari_ci(v[2], v[0], v[1]), v[3], &what),
            6 => assert_eq!(grid::min_image_shift(v[0], v[1]), v[2], "{what}"),
            7 => {
                let (dist, moved) = grid::periodic_distance(
                    vec3(&v[0..3]),
                    vec3(&v[3..6]),
                    vec3(&v[6..9]),
                    v[9] * v[10],
                );
                for (a, b) in [dist.x, dist.y, dist.z, moved.x, moved.y, moved.z]
                    .into_iter()
                    .zip(&v[11..17])
                {
                    close(a, *b, &what);
                }
            }
            8 => {
                let cell = Vec3::new(v[3], v[3], v[3]);
                let grid = Grid::new(vec3(&v[0..3]), cell, [1, 1, 1], [false; 3]).unwrap();
                let pos = grid.position(vec3(&v[4..7])).unwrap();
                assert_eq!(pos.map(f64::from), [v[7], v[8], v[9]], "{what}");
            }
            9 => {
                let mask = v[3] as u32;
                let periodic = [mask & 1 != 0, mask & 2 != 0, mask & 4 != 0];
                let size = [v[0] as i32, v[1] as i32, v[2] as i32];
                let grid = Grid::new(Vec3::ZERO, Vec3::new(1., 1., 1.), size, periodic).unwrap();
                let hash = grid.hash([v[4] as i32, v[5] as i32, v[6] as i32]);
                assert_eq!(f64::from(hash), v[7], "{what}");
            }
            10 => {
                let size = [v[0] as i32, v[1] as i32, v[2] as i32];
                let grid = Grid::new(Vec3::ZERO, Vec3::new(1., 1., 1.), size, [false; 3]).unwrap();
                let id = grid.cell_id([v[3] as i32, v[4] as i32, v[5] as i32]);
                assert_eq!(f64::from(id.unwrap_or(grid.cell_count())), v[6], "{what}");
                assert_eq!(id.is_none(), v[6] == f64::from(grid.cell_count()), "{what}");
            }
            11 => {
                let reduced = grid::reduce_index(v[0] as i32, v[1] as i32, v[2] != 0.);
                assert_eq!(f64::from(reduced), v[3], "{what}");
            }
            12 => assert_eq!(
                f64::from(grid::cell_pos(v[0] as i32, v[1] as i32)),
                v[2],
                "{what}"
            ),
            13 => {
                let c: [u32; 8] = std::array::from_fn(|i| v[i] as u32);
                assert_eq!(
                    f64::from(grid::center_cell_id(&c, v[8] as u32)),
                    v[9],
                    "{what}"
                );
            }
            14 => {
                let rows = grid::rotation_matrix([v[0], v[1], v[2], v[3]]);
                let flat: Vec<f64> = rows.iter().flat_map(|r| [r.x, r.y, r.z]).collect();
                for (a, b) in flat.iter().zip(&v[4..13]) {
                    close(*a, *b, &what);
                }
            }
            15 => {
                let rows = grid::rotation_matrix([v[0], v[1], v[2], v[3]]);
                let r = grid::inverse_rotate(rows, vec3(&v[4..7]));
                for (a, b) in [r.x, r.y, r.z].into_iter().zip(&v[7..10]) {
                    close(a, *b, &what);
                }
            }
            _ => panic!("unknown tag in {what}"),
        }
    }
    eprintln!(
        "largest error of {} rows: {:e}",
        rows().len(),
        REPLAY.largest()
    );
    // Every group of the reference is present.
    assert_eq!(
        counts[1..].iter().filter(|&&n| n == 0).count(),
        0,
        "{counts:?}"
    );
}

#[test]
fn rejects_invalid_parameters_without_panicking() {
    for kernel in KERNELS {
        for h in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(kernel.value(0.1, h).is_nan());
            assert!(kernel.gradient(Vec3::X, h).x.is_nan());
            assert!(kernel.support_radius(h).is_nan());
        }
        assert!(kernel.value(f64::NAN, 1.).is_nan());
    }
    assert!(Eos::Tait.pressure(1., 0., 1., 0.).is_nan());
    assert!(Eos::Tait.density(1., 1., 0., 0.).is_nan());
    assert!(Eos::Tait.pressure(1., 1., 1., f64::NAN).is_nan());
    assert!(Eos::Isothermal.pressure(1., 1., 1., f64::NAN).is_finite());
    assert!(sph::ferrari_ci(1., 0., 1.).is_nan());
    let one = Vec3::new(1., 1., 1.);
    assert!(Grid::new(Vec3::ZERO, one, [0, 1, 1], [false; 3]).is_none());
    assert!(Grid::new(Vec3::ZERO, Vec3::new(1., -1., 1.), [1, 1, 1], [false; 3]).is_none());
    assert!(Grid::new(Vec3::new(f64::NAN, 0., 0.), one, [1, 1, 1], [false; 3]).is_none());
    let grid = Grid::new(Vec3::ZERO, one, [2, 2, 2], [false; 3]).unwrap();
    assert!(grid.position(Vec3::new(1e30, 0., 0.)).is_none());
    assert_eq!(grid::reduce_index(5, 0, true), 0);
    assert_eq!(grid::min_image_shift(1., f64::NAN), 0.);
}

#[test]
fn documented_upstream_constant_matches_the_truncated_pi() {
    // INVPI of SphGeneral.cuh is 0.31830988618379, 2.1e-15 below 1/pi.
    let relative = (std::f64::consts::FRAC_1_PI - sph::INVPI) / sph::INVPI;
    assert!(relative > 2.0e-15 && relative < 2.2e-15, "{relative}");
}

#[test]
fn gradients_vanish_below_epsilon() {
    assert_eq!(sph::EPSILON, 1e-8);
    for kernel in [Kernel::Quadratic, Kernel::CubicSpline] {
        let at = |q: f64| kernel.gradient(Vec3::new(q * sph::EPSILON, 0., 0.), 1.);
        assert_eq!(at(0.99), Vec3::ZERO, "{kernel:?}");
        assert!(at(1.01).x < 0., "{kernel:?}");
    }
}
