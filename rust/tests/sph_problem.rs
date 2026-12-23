//! Replays sph-problem.csv, the particle and boundary-marker grids of the real ChFsiProblemSPH
//! member functions (src/tests/rust/sph-problem.sh): the box and height-map Construct and
//! AddBoxContainer of ChFsiProblemCartesian (every container side, three height maps with uniform
//! and variable depth, a reversed height range), Construct and AddCylindricalContainer of
//! ChFsiProblemCylindrical (filled, annular, every wall), ProcessBody with spheres, boxes and
//! cylinders on rotated bodies, Initialize with its offsets, boxes and default or given
//! computational domain, and Snap2Grid and Grid2Point on both grids.
//!
//! Tolerance, declared before the comparison: counts, grid coordinates, removed particles and
//! boundary conditions are exact; positions and boxes are within 1e-12 max(1, |reference|). The
//! Cartesian positions are products of integers and the spacing and agree to the last bit; the
//! cylindrical ones go through sin and cos, whose last bit may differ between C libraries.
//! The cylindrical cases replay with `compiled_quirks`, which keeps the coincident side-wall
//! markers of the C++ (see `chrono_rs::sph::problem`).
use chrono_rs::{
    geometry::Aabb,
    math::{Frame, Quat, Vec3},
    sph::problem::{BcType, Grid, Markers, Problem, Shape},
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
    ops: Vec<Vec<f64>>,
    levels: Vec<u16>,
    shapes: Vec<Vec<f64>>,
    body_bce: Vec<Vec3>,
    removed: Option<usize>,
    summary: Vec<f64>,
    sph: Vec<Vec<f64>>,
    bce: Vec<Vec<f64>>,
    snap: Vec<Vec<f64>>,
    point: Vec<Vec<f64>>,
}

fn cases() -> BTreeMap<usize, Case> {
    let mut cases: BTreeMap<usize, Case> = BTreeMap::new();
    for r in rows(include_str!("sph-problem.csv")) {
        let c = cases.entry(r[1] as usize).or_default();
        let v = r[2..].to_vec();
        match r[0] as i32 {
            1 => c.head = v,
            2 => c.ops.push(v),
            3 => c.levels = v.iter().map(|&x| x as u16).collect(),
            4 => c.shapes.push(v),
            5 => c.body_bce.push(vec3(&v)),
            6 => c.removed = Some(v[0] as usize),
            7 => c.summary = v,
            8 => c.sph.push(v),
            9 => c.bce.push(v),
            10 => c.snap.push(v),
            11 => c.point.push(v),
            t => panic!("unknown tag {t}"),
        }
    }
    cases
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

fn bc(x: f64) -> BcType {
    [BcType::None, BcType::Periodic, BcType::InletOutlet][x as usize]
}

fn shape(v: &[f64]) -> Shape {
    let (center, rot) = (vec3(&v[1..4]), quat(&v[4..8]));
    match v[0] as i32 {
        0 => Shape::Sphere {
            center,
            radius: v[8],
        },
        1 => Shape::Box {
            center,
            rot,
            dims: vec3(&v[8..11]),
        },
        _ => Shape::Cylinder {
            center,
            rot,
            radius: v[8],
            length: v[9],
        },
    }
}

/// Build the problem of one case and return it with the particles that ProcessBody removed.
fn build(c: &Case, quirks: bool) -> (Problem, Option<usize>) {
    let grid = if c.head[0] == 0. {
        Grid::Cartesian
    } else {
        Grid::Cylindrical
    };
    let mut p = Problem::new(grid, c.head[1], c.head[2] as usize).unwrap();
    p.set_compiled_quirks(quirks);
    let mut removed = None;
    for op in &c.ops {
        let a = &op[1..];
        match op[0] as i32 {
            0 => p
                .construct_box(vec3(a), vec3(&a[3..]), a[6] as i32)
                .unwrap(),
            1 => {
                let n = p
                    .add_box_container(vec3(a), vec3(&a[3..]), a[6] as i32)
                    .unwrap();
                assert_eq!(n, p.num_bce());
            }
            2 => p
                .construct_height_map(
                    a[0] as usize,
                    &c.levels,
                    a[2],
                    a[3],
                    [a[4], a[5]],
                    a[6],
                    a[7] != 0.,
                    vec3(&a[8..]),
                    a[11] as i32,
                )
                .unwrap(),
            3 => p
                .construct_cylinder(a[0], a[1], a[2], vec3(&a[3..]), a[6] as i32)
                .unwrap(),
            4 => {
                p.add_cylindrical_container(a[0], a[1], a[2], vec3(&a[3..]), a[6] as i32)
                    .unwrap();
            }
            5 => assert!(p.set_computational_domain(
                Aabb {
                    min: vec3(a),
                    max: vec3(&a[3..])
                },
                [bc(a[6]), bc(a[7]), bc(a[8])]
            )),
            6 => {
                let frame = Frame::new(vec3(a), quat(&a[3..]));
                let shapes: Vec<Shape> = c.shapes.iter().map(|s| shape(s)).collect();
                removed = Some(p.remove_inside(frame, &shapes, &c.body_bce).unwrap());
            }
            o => panic!("unknown operation {o}"),
        }
    }
    (p, removed)
}

fn check_points(what: &str, grid: &[[i32; 3]], pos: &[Vec3], expected: &[Vec<f64>]) {
    assert_eq!(grid.len(), expected.len(), "{what} count");
    for ((g, p), e) in grid.iter().zip(pos).zip(expected) {
        assert_eq!(
            [g[0] as f64, g[1] as f64, g[2] as f64],
            [e[0], e[1], e[2]],
            "{what} grid point"
        );
        for (a, b) in [p.x, p.y, p.z].iter().zip(&e[3..6]) {
            REPLAY.close(*a, *b, what);
        }
    }
}

fn check_box(what: &str, b: Aabb, e: &[f64]) {
    for (a, x) in [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
        .iter()
        .zip(e)
    {
        REPLAY.close(*a, *x, what);
    }
}

fn check_summary(m: &Markers, p: &Problem, s: &[f64]) {
    assert_eq!((m.sph.len(), m.bce.len()), (s[0] as usize, s[1] as usize));
    let (os, ob) = p.offsets();
    for (a, b) in [os.x, os.y, os.z, ob.x, ob.y, ob.z].iter().zip(&s[2..8]) {
        REPLAY.close(*a, *b, "offsets");
    }
    check_box("sph box", m.sph_aabb, &s[8..14]);
    check_box("box", m.aabb, &s[14..20]);
    check_box("domain", m.domain, &s[20..26]);
    assert_eq!(m.bc, [bc(s[26]), bc(s[27]), bc(s[28])]);
}

#[test]
fn problem_grids_match_the_reference() {
    let mut checked = 0;
    for (id, c) in cases() {
        if c.ops.is_empty() {
            continue;
        }
        let (p, removed) = build(&c, true);
        assert_eq!(removed, c.removed, "case {id} removed particles");
        let m = p.initialize().unwrap();
        check_summary(&m, &p, &c.summary);
        let sph: Vec<[i32; 3]> = p.sph_points().collect();
        let bce: Vec<[i32; 3]> = p.bce_points().collect();
        check_points("sph", &sph, &m.sph, &c.sph);
        check_points("bce", &bce, &m.bce, &c.bce);
        checked += 1;
    }
    assert_eq!(checked, 16);
    println!("largest relative error {:e}", REPLAY.largest());
}

#[test]
fn snap_and_grid_points_match_the_reference() {
    for (_, c) in cases().into_iter().filter(|(_, c)| !c.snap.is_empty()) {
        let grid = if c.head[0] == 0. {
            Grid::Cartesian
        } else {
            Grid::Cylindrical
        };
        let p = Problem::new(grid, c.head[1], c.head[2] as usize).unwrap();
        for r in &c.snap {
            let g = p.snap_to_grid(vec3(r)).unwrap();
            assert_eq!([g[0] as f64, g[1] as f64, g[2] as f64], [r[3], r[4], r[5]]);
        }
        for r in &c.point {
            let x = p.grid_to_point([r[0] as i32, r[1] as i32, r[2] as i32]);
            for (a, b) in [x.x, x.y, x.z].iter().zip(&r[3..6]) {
                REPLAY.close(*a, *b, "Grid2Point");
            }
        }
    }
}

/// The documented default drops the side-wall markers that coincide with angle zero; the
/// distinct positions are those of the compiled C++.
#[test]
fn default_cylinder_walls_drop_only_coincident_markers() {
    for (id, c) in cases() {
        if c.ops.is_empty() || c.head[0] == 0. {
            continue;
        }
        let distinct = |m: &Markers| {
            let mut v: Vec<[i64; 3]> = m
                .bce
                .iter()
                .map(|p| [p.x, p.y, p.z].map(|x| (x * 1e9).round() as i64))
                .collect();
            v.sort_unstable();
            v.dedup();
            v
        };
        let quirk = build(&c, true).0.initialize().unwrap();
        let fixed = build(&c, false).0.initialize().unwrap();
        assert_eq!(distinct(&quirk), distinct(&fixed), "case {id}");
        assert_eq!(
            distinct(&fixed).len(),
            fixed.bce.len(),
            "case {id} has coincident markers"
        );
        assert_eq!(quirk.sph, fixed.sph);
    }
}

const FLUID_FILES: [&str; 8] = [
    "baffle_flow/sph.yaml",
    "cylinder_drop/sph.yaml",
    "dam_break/sph.yaml",
    "flexible_cable/sph_cfd.yaml",
    "flexible_cable/sph_crm.yaml",
    "flexible_cable_shaking_tank/sph.yaml",
    "sphere_drop/sph.yaml",
    "wave_tank/sph.yaml",
];

fn description(name: &str) -> chrono_rs::mbs_yaml::sph::SphDescription {
    use chrono_rs::mbs_yaml::sph::{ReadOptions, SphDescription};
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/yaml/fsi");
    let label = format!("{root}/{name}");
    let text = std::fs::read_to_string(&label).unwrap();
    let folder = label.rsplit_once('/').unwrap().0.to_owned();
    let read = move |n: &str| std::fs::read_to_string(format!("{folder}/{n}")).ok();
    // As compiled: the wave tank solver file spells DIFUSSION, which the C++ reader replaces by its default.
    SphDescription::load(
        &label,
        &text,
        &read,
        ReadOptions {
            compiled_quirks: true,
        },
    )
    .unwrap()
}

/// Each fluid file of data/yaml/fsi builds its problem as ChParserSphYAML::CreateFsiProblemSPH does:
/// the block of particles, the container and the computational domain of the description. The wave
/// tank (ChFsiProblemWavetank) is not built.
#[test]
fn yaml_fluid_files_build_their_problems() {
    use chrono_rs::mbs_yaml::sph::{Domain, GeometryType};
    use chrono_rs::sph::problem::Error;
    let mut built = 0;
    for name in FLUID_FILES {
        let d = description(name);
        let result = Problem::from_description(&d);
        if d.wave_tank.is_some() {
            assert_eq!(result.err(), Some(Error::Unsupported), "{name}");
            continue;
        }
        let (p, props) = result.unwrap();
        let m = p.initialize().unwrap();
        let s = d.sph.initial_spacing;
        assert_eq!(p.spacing(), s);
        assert_eq!(p.num_bce_layers(), d.sph.num_bce_layers as usize);
        match (d.geometry_type, d.fluid_domain.unwrap()) {
            (GeometryType::Cartesian, Domain::Box(b)) => {
                let n = |x: f64| (x / s).round() as usize + 1;
                assert_eq!(
                    m.sph.len(),
                    n(b.dimensions.x) * n(b.dimensions.y) * n(b.dimensions.z),
                    "{name}"
                );
                assert_eq!(
                    p.offsets().0,
                    b.origin - Vec3::new(b.dimensions.x / 2., b.dimensions.y / 2., 0.)
                );
                assert!((m.sph_aabb.min - p.offsets().0).norm() < 1e-12);
            }
            _ => assert!(!m.sph.is_empty()),
        }
        if let Some(c) = d.computational_domain {
            assert_eq!(
                (m.domain.min, m.domain.max, m.bc),
                (c.min, c.max, c.bc),
                "{name}"
            );
        } else {
            let g = s * d.sph.num_bce_layers as f64;
            assert!(
                (m.domain.min - (m.aabb.min - Vec3::new(g, g, g))).norm() < 1e-12,
                "{name}"
            );
        }
        let top = m.sph.iter().fold(f64::MIN, |a, p| a.max(p.z));
        let state = props.state(Vec3::new(0., 0., top)).unwrap();
        assert!(state.density > 0. && state.velocity.is_finite());
        built += 1;
    }
    assert_eq!(built, 7);
}
