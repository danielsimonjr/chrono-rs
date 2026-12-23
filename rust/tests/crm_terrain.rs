//! Replays crm-terrain.csv, the moving patch of the real CRMTerrain (ConstructMovingPatch,
//! Synchronize, UpdateAABBs) on the real ChFsiProblemCartesian construction and Initialize, with
//! the real functors of SphParticleRelocator.cu (src/tests/rust/sph-problem.sh): three patches,
//! eleven synchronizations (moves and holds, two and three moves in a row, a zero shift, a buffer
//! longer than the patch), particles moved into and out of the rear slab with a state to reset.
//!
//! Tolerance, declared before the comparison: counts, flags, grid indices and the order of the
//! markers are exact (the generator partitions stably, as the port does); positions, boxes and
//! states are within 1e-12 max(1, |reference|). The patch replays with `compiled_quirks`, which
//! keeps the index update of the C++ (see `chrono_rs::terrain::crm`).
use chrono_rs::{
    math::Vec3,
    sph::{dynamics::Marker, relocator::DefaultProperties},
    terrain::crm::CrmTerrain,
};
use std::collections::BTreeMap;

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{rows, vec3, Replay};

const TOLERANCE: f64 = 1e-12;
static REPLAY: Replay = Replay::new(TOLERANCE);

#[derive(Default)]
struct Case {
    head: Vec<f64>,
    /// Per step (-1 for the initial state): the summary, the particles, the markers, the moves.
    summary: BTreeMap<i64, Vec<f64>>,
    sph: BTreeMap<i64, Vec<Vec<f64>>>,
    bce: BTreeMap<i64, Vec<Vec<f64>>>,
    moves: BTreeMap<i64, Vec<Vec<f64>>>,
}

fn cases() -> BTreeMap<usize, Case> {
    let mut cases: BTreeMap<usize, Case> = BTreeMap::new();
    for r in rows(include_str!("crm-terrain.csv")) {
        let c = cases.entry(r[1] as usize).or_default();
        let v = r[2..].to_vec();
        let step = v[0] as i64;
        match r[0] as i32 {
            20 => c.head = v,
            21 => {
                c.summary.insert(step, v);
            }
            22 => c.sph.entry(step).or_default().push(v),
            23 => c.bce.entry(step).or_default().push(v),
            24 => c.moves.entry(step).or_default().push(v),
            t => panic!("unknown tag {t}"),
        }
    }
    cases
}

fn close_all(what: &str, a: &[f64], b: &[f64]) {
    assert_eq!(a.len(), b.len(), "{what}");
    for (x, y) in a.iter().zip(b) {
        REPLAY.close(*x, *y, what);
    }
}

fn check(t: &CrmTerrain, c: &Case, step: i64) {
    let s = &c.summary[&step];
    let p = t.patch();
    assert_eq!(t.patch_moved(), s[2] != 0., "step {step} moved");
    assert_eq!(
        [p.rear, p.front, p.shift],
        [s[3] as i32, s[4] as i32, s[5] as i32],
        "step {step} indices"
    );
    let b =
        |x: chrono_rs::geometry::Aabb| vec![x.min.x, x.min.y, x.min.z, x.max.x, x.max.y, x.max.z];
    close_all("rear box", &b(p.rear_box), &s[6..12]);
    close_all("front box", &b(p.front_box), &s[12..18]);
    let g = p.front_grid;
    let grid: Vec<f64> = g.min.iter().chain(&g.max).map(|&x| f64::from(x)).collect();
    assert_eq!(grid, s[18..24].to_vec(), "step {step} destination grid");
    close_all("domain", &b(t.domain().0), &s[24..30]);
    let sph = &c.sph[&step];
    assert_eq!(t.particles().len(), sph.len());
    for ((m, tau), e) in t.particles().iter().zip(t.particle_stress()).zip(sph) {
        let v = [
            m.position.x,
            m.position.y,
            m.position.z,
            m.rho_pres_mu[0],
            m.rho_pres_mu[1],
            m.rho_pres_mu[2],
            m.rho_pres_mu[3],
        ];
        close_all("particle", &v, &e[2..9]);
        let w = [
            m.velocity.x,
            m.velocity.y,
            m.velocity.z,
            tau[0].x,
            tau[0].y,
            tau[0].z,
            tau[1].x,
            tau[1].y,
            tau[1].z,
        ];
        close_all("particle state", &w, &e[9..18]);
    }
    let bce = &c.bce[&step];
    assert_eq!(t.markers().len(), bce.len());
    for (m, e) in t.markers().iter().zip(bce) {
        let v = [
            m.position.x,
            m.position.y,
            m.position.z,
            m.rho_pres_mu[0],
            m.rho_pres_mu[1],
            m.rho_pres_mu[2],
            m.rho_pres_mu[3],
        ];
        close_all("marker", &v, &e[2..9]);
    }
}

#[test]
fn moving_patch_matches_the_reference() {
    let mut steps = 0;
    for (id, c) in cases() {
        let h = &c.head;
        let props = DefaultProperties {
            rho0: h[2],
            mu0: h[3],
        };
        let mut t =
            CrmTerrain::moving_patch(h[0], h[1] as usize, props, vec3(&h[4..7]), h[7], h[8])
                .unwrap();
        t.set_compiled_quirks(true);
        check(&t, &c, -1);
        for (&step, s) in c.summary.range(0..) {
            for m in c.moves.get(&step).into_iter().flatten() {
                let state = Marker {
                    position: vec3(&m[2..5]),
                    velocity: Vec3::new(0.1, -0.2, 0.3),
                    rho_pres_mu: [h[2] * 1.01, 250., h[3] * 2., 0.],
                };
                assert!(t.set_particle(
                    m[1] as usize,
                    state,
                    [Vec3::new(-250., -240., -260.), Vec3::new(1., 2., 3.)]
                ));
            }
            t.synchronize(s[1]);
            check(&t, &c, step);
            steps += 1;
        }
        assert!(id < 3);
    }
    assert_eq!(steps, 13);
    println!("largest relative error {:e}", REPLAY.largest());
}
