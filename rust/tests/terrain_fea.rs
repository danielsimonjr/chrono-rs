//! Replays terrain-fea.csv (FEATerrain.cpp, src/tests/rust/terrain-fea.sh).
use chrono_rs::{
    math::Vec3,
    terrain::{FeaSoil, FeaTerrain, MAX_FEA_TERRAIN_ELEMENTS},
};

const CSV: &str = include_str!("terrain-fea.csv");
/// Mesh layout, soil and queries are exact closed forms: 1e-15 covers the
/// rounding of start + i d. Positions after the elastic steps carry the
/// linear solve of a 102-unknown system: 1e-11 m.
const TOL: f64 = 1e-15;
const STEP_TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn scene(index: usize) -> FeaTerrain {
    let mut t = FeaTerrain::new();
    let (start, size, divisions) = if index == 0 {
        (
            Vec3::new(-0.4, -0.2, -0.2),
            Vec3::new(0.8, 0.4, 0.2),
            [4, 2, 1],
        )
    } else if index == 3 {
        // N_x != N_y below the top layer: the compiled y-side indices fix
        // interior node 22 and leave side nodes 20 and 24 free.
        (
            Vec3::new(-0.4, -0.2, -0.4),
            Vec3::new(0.8, 0.4, 0.4),
            [4, 2, 2],
        )
    } else {
        let soil = FeaSoil {
            density: 1800.,
            young: 2e6,
            poisson: 0.25,
            yield_stress: 2000.,
            hardening_slope: 1000.,
            friction_angle: 20.,
            dilatancy_angle: 5.,
        };
        assert!(t.set_soil(soil));
        t.register_friction_functor(Some(std::sync::Arc::new(|p: Vec3| {
            (0.5 + 0.1 * p.x - 0.2 * p.y) as f32
        })));
        (Vec3::ZERO, Vec3::new(0.4, 0.4, 0.4), [2, 2, 2])
    };
    // The compiled side indices of FEATerrain.cpp:147 and :151.
    t.set_compiled_quirks(true);
    t.set_plasticity(index < 2);
    assert!(t.initialize(start, size, divisions, [0., 0., -9.81]));
    t
}

#[test]
fn fea_terrain_matches_the_compiled_class() {
    let rows = rows();
    assert_eq!(rows.len(), 1380);
    let mut largest = [0f64; 2];
    let mut check = |a: f64, b: f64, tol: f64, k: usize, what: &str| {
        let e = (a - b).abs();
        largest[k] = largest[k].max(e);
        assert!(e <= tol, "{what}: {a} vs {b}");
    };
    for s in 0..4 {
        let mut t = scene(s);
        let mine: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] as usize == s).collect();
        let mut stepped = 0;
        let initial = t.mesh().unwrap().clone();
        for r in mine {
            match r[1] as usize {
                0 => {
                    let p = t.soil();
                    let v = [
                        p.density,
                        p.young,
                        p.poisson,
                        p.yield_stress,
                        p.hardening_slope,
                        p.friction_angle,
                        p.dilatancy_angle,
                    ];
                    assert_eq!(&v[..], &r[2..]);
                }
                1 => {
                    let (x, _) = t.mesh().unwrap().node(r[2] as usize).unwrap();
                    for c in 0..3 {
                        check(x[c], r[3 + c], TOL, 0, "node");
                    }
                    assert_eq!(t.fixed()[r[2] as usize], r[6] == 1., "fixed {s} {}", r[2]);
                }
                2 => {
                    let (ids, _) = t.mesh().unwrap().element(r[2] as usize).unwrap();
                    let expected: Vec<usize> = r[3..12].iter().map(|&v| v as usize).collect();
                    assert_eq!(ids, &expected[..]);
                }
                3 => {
                    let loc = Vec3::new(r[2], r[3], r[4]);
                    let (p, n) = (t.point(loc), t.normal(loc));
                    let got = [
                        t.height(loc),
                        p.x,
                        p.y,
                        p.z,
                        n.x,
                        n.y,
                        n.z,
                        f64::from(t.coefficient_friction(loc)),
                    ];
                    assert_eq!(&got[..], &r[5..13]);
                }
                kind if s < 2 => {
                    // The compiled plastic bricks give a NaN solve: every
                    // node stays where Initialize put it.
                    let node = r[3] as usize;
                    let start = initial.node(node).unwrap().0;
                    let width = if kind == 4 { 3 } else { 9 };
                    assert_eq!(&r[4..4 + width], start, "scene {s} node {node}");
                }
                kind => {
                    let step = r[2] as usize;
                    while stepped < step {
                        if stepped == 0 && s != 3 {
                            t.mesh_mut()
                                .unwrap()
                                .set_force(22, [0., 0., -3000.])
                                .unwrap();
                        }
                        t.mesh_mut().unwrap().step_chrono_implicit(0.002).unwrap();
                        stepped += 1;
                    }
                    let (x, _) = t.mesh().unwrap().node(r[3] as usize).unwrap();
                    let width = if kind == 4 { 3 } else { 9 };
                    for c in 0..width {
                        check(x[c], r[4 + c], STEP_TOL, 1, "step");
                    }
                }
            }
        }
    }
    eprintln!(
        "largest errors: layout {:e}, steps {:e}",
        largest[0], largest[1]
    );
}

#[test]
fn below_the_yield_stress_the_plastic_soil_moves_as_the_elastic_one() {
    // The compiled class fails every plastic step (NaN residual of the solve;
    // ChElementHexaANCF_3813_9.cpp:781 divides by the root of J2, zero at a
    // stress-free point). Under its own weight the default soil stays below
    // the yield stress, so the port's plastic step equals the elastic step.
    let run = |plastic: bool| {
        let mut t = FeaTerrain::new();
        t.set_plasticity(plastic);
        assert!(t.initialize(
            Vec3::new(-0.4, -0.2, -0.2),
            Vec3::new(0.8, 0.4, 0.2),
            [4, 2, 1],
            [0., 0., -9.81]
        ));
        for _ in 0..5 {
            t.mesh_mut().unwrap().step_chrono_implicit(0.002).unwrap();
        }
        (0..t.mesh().unwrap().node_count())
            .flat_map(|i| t.mesh().unwrap().node(i).unwrap().0.to_vec())
            .collect::<Vec<_>>()
    };
    let (plastic, elastic) = (run(true), run(false));
    assert_eq!(plastic, elastic);
    // The soil sank: the top free nodes moved down.
    let top = 3 * 22 + 2;
    assert!(
        plastic[top] < 0. && plastic[top] > -1e-3,
        "{}",
        plastic[top]
    );
}

#[test]
fn every_brick_carries_the_initialize_settings() {
    use chrono_rs::hexa_ancf_3813_9::{ConeMatch, Formulation, HenckyPlasticity, Law};
    let mut t = scene(1);
    let law = Law::DruckerPrager {
        friction: 20.,
        dilatancy: 5.,
        cone: ConeMatch::Shear,
    };
    let expected = Formulation::Hencky(Some(
        HenckyPlasticity::new(law, 2000., 1000., 50, 1e-8).unwrap(),
    ));
    let mesh = t.mesh().unwrap();
    for e in 0..mesh.element_count() {
        let brick = mesh.element(e).unwrap().1;
        assert_eq!(brick.formulation(), &expected);
        assert_eq!(brick.density(), 1800.);
    }
    t.set_plasticity(false);
    assert!(t.initialize(Vec3::ZERO, Vec3::new(1., 1., 1.), [1, 1, 1], [0.; 3]));
    assert_eq!(
        t.mesh().unwrap().element(0).unwrap().1.formulation(),
        &Formulation::Hencky(None)
    );
}

#[test]
fn documented_side_nodes_and_rejections() {
    // 4 x 2 x 1: corner nodes 5 x 3 per layer. The documented sides fix the
    // whole bottom layer and the outer ring of the top layer stays free
    // (sides are fixed below the top layer only); the compiled indices of
    // the y sides, (iy + iz 3) 3 and 4 + 3 iy, fix 0, 3, 6 and 4, 7, 10.
    let mut t = FeaTerrain::new();
    assert!(t.initialize(Vec3::ZERO, Vec3::new(0.8, 0.4, 0.2), [4, 2, 1], [0.; 3]));
    assert!(t.fixed()[..15].iter().all(|&f| f) && t.fixed()[15..].iter().all(|&f| !f));
    let mut q = FeaTerrain::new();
    q.set_compiled_quirks(true);
    assert!(q.initialize(Vec3::ZERO, Vec3::new(0.8, 0.4, 0.2), [4, 2, 1], [0.; 3]));
    assert_eq!(q.fixed(), t.fixed());
    // Two layers: the side nodes of layer 1 (5, 9 on x; 15..19 and 25..29 on y).
    assert!(t.initialize(Vec3::ZERO, Vec3::new(0.8, 0.4, 0.4), [4, 2, 2], [0.; 3]));
    let free: Vec<usize> = (15..30).filter(|&i| !t.fixed()[i]).collect();
    assert_eq!(free, [21, 22, 23]);
    assert!(q.initialize(Vec3::ZERO, Vec3::new(0.8, 0.4, 0.4), [4, 2, 2], [0.; 3]));
    let free: Vec<usize> = (15..30).filter(|&i| !q.fixed()[i]).collect();
    // (iy + 3) 3 fixes 9, 12, 15 and 4 + 15 + 3 iy fixes 19, 22, 25.
    // so node 22, inside the layer, is fixed and the side nodes 20 and 24 free.
    assert_eq!(free, [20, 21, 23, 24]);
    // 2 x 4 x 1: the compiled far y side, 2 + 5 iy... runs past the corners.
    let mut tall = FeaTerrain::new();
    tall.set_compiled_quirks(true);
    assert!(!tall.initialize(Vec3::ZERO, Vec3::new(0.4, 0.8, 0.2), [2, 4, 3], [0.; 3]));
    assert!(tall.mesh().is_none());
    assert!(t.initialize(Vec3::ZERO, Vec3::new(0.4, 0.8, 0.2), [2, 4, 3], [0.; 3]));
    // Rejections leave the terrain unchanged.
    let before = t.mesh().unwrap().node_count();
    for (size, divs) in [
        (Vec3::new(0., 1., 1.), [1, 1, 1]),
        (Vec3::new(f64::NAN, 1., 1.), [1, 1, 1]),
        (Vec3::new(1., 1., 1.), [0, 1, 1]),
        (Vec3::new(1., 1., 1.), [MAX_FEA_TERRAIN_ELEMENTS + 1, 1, 1]),
        (Vec3::new(1., 1., 1.), [usize::MAX, 2, 1]),
    ] {
        assert!(!t.initialize(Vec3::ZERO, size, divs, [0.; 3]));
    }
    assert!(!t.initialize(
        Vec3::ZERO,
        Vec3::new(1., 1., 1.),
        [1, 1, 1],
        [f64::NAN, 0., 0.]
    ));
    assert_eq!(t.mesh().unwrap().node_count(), before);
    assert!(t.initialize(
        Vec3::ZERO,
        Vec3::new(1., 1., 1.),
        [MAX_FEA_TERRAIN_ELEMENTS, 1, 1],
        [0.; 3]
    ));
    let soil = t.soil();
    for bad in [
        FeaSoil { young: 0., ..soil },
        FeaSoil {
            poisson: 0.5,
            ..soil
        },
        FeaSoil {
            density: -1.,
            ..soil
        },
        FeaSoil {
            friction_angle: 90.,
            ..soil
        },
        FeaSoil {
            dilatancy_angle: f64::NAN,
            ..soil
        },
        FeaSoil {
            yield_stress: f64::INFINITY,
            ..soil
        },
    ] {
        assert!(!t.set_soil(bad));
    }
    assert_eq!(t.soil(), FeaSoil::default());
    assert_eq!(t.coefficient_friction(Vec3::new(1., 2., 3.)), 0.8);
    assert_eq!(t.point(Vec3::new(1., 2., 3.)), Vec3::new(1., 2., 0.));
}

/// The compiled-quirk switch of the terrain also selects the compiled
/// linearized Euler step of its mesh, which damps twice, before and after
/// Initialize; off, the mesh takes the documented step.
#[test]
fn compiled_quirks_reach_the_mesh() {
    let mut t = FeaTerrain::new();
    let box_ = |t: &mut FeaTerrain| {
        assert!(t.initialize(
            Vec3::ZERO,
            Vec3::new(0.4, 0.4, 0.4),
            [2, 2, 2],
            [0., 0., -9.81]
        ))
    };
    box_(&mut t);
    assert!(!t.mesh().unwrap().compiled_quirks());
    t.set_compiled_quirks(true);
    assert!(t.mesh().unwrap().compiled_quirks());
    box_(&mut t);
    assert!(t.mesh().unwrap().compiled_quirks());
    t.set_compiled_quirks(false);
    assert!(!t.mesh().unwrap().compiled_quirks());
}
