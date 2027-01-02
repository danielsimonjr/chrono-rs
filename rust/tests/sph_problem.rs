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
    let mut built = 0;
    for name in FLUID_FILES {
        let d = description(name);
        let result = Problem::from_description(&d);
        let (p, props) = result.unwrap();
        let s = d.sph.initial_spacing;
        if let Some(t) = &d.wave_tank {
            // The rows of the free surface reach the end wall and the wave maker follows the file.
            let (m, w) = (p.initialize().unwrap(), p.wavemaker().unwrap());
            assert!((w.size.y - t.dimensions.y).abs() < 1e-12, "{name}");
            let top = m.sph.iter().fold(f64::MIN, |a, p| a.max(p.z));
            assert!((top - t.origin.z - t.depth).abs() < s, "{name}: {top}");
            built += 1;
            continue;
        }
        let m = p.initialize().unwrap();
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
    assert_eq!(built, 8);
}

fn sphere_drop() -> chrono_rs::mbs_yaml::fsi::FsiDescription {
    use chrono_rs::mbs_yaml::{fsi::FsiDescription, sph::ReadOptions};
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/yaml/fsi/sphere_drop");
    let read = |n: &str| std::fs::read_to_string(format!("{folder}/{n}")).ok();
    let text = read("fsi_sphere_drop.yaml").unwrap();
    let options = ReadOptions {
        compiled_quirks: true,
    };
    FsiDescription::load_with(&text, &read, folder, &|_| false, options).unwrap()
}

struct Drop {
    s: chrono_rs::sph::problem::FsiSetup,
    system: chrono_rs::physics::System,
    id: usize,
    config: chrono_rs::sph::run::Config,
    d: chrono_rs::mbs_yaml::sph::SphDescription,
    gravity: Vec3,
    rho0: f64,
    d0: f64,
    radius: f64,
}

impl Drop {
    /// The fluid particles (position, density, pressure) and the body markers of the fluid.
    fn particles(&self) -> Vec<(Vec3, f64, f64)> {
        let f = self.s.fsi.fluid();
        let a = f.state();
        (0..f.num_fluid())
            .map(|i| (a.position[i], a.rho_pres_mu[i][0], a.rho_pres_mu[i][1]))
            .collect()
    }

    fn body_markers(&self) -> &[Vec3] {
        let f = self.s.fsi.fluid();
        &f.state().position[f.num_fluid() + f.num_wall()..]
    }
}

/// Pose of the sphere body: COM position and orientation, REF frame in COM axes, and the
/// sphere center in the REF frame.
struct Pose {
    com: Vec3,
    rot: Quat,
    reference_to_com: Frame,
    center: Vec3,
}

/// sphere_drop of data/yaml/fsi built from its description with the sphere centered at `z` (m).
fn drop_setup(z: f64) -> Drop {
    drop_setup_at(
        Pose {
            com: Vec3::new(0., 0., z),
            rot: Quat::IDENTITY,
            reference_to_com: Frame::IDENTITY,
            center: Vec3::ZERO,
        },
        None,
    )
}

/// [drop_setup] with the fluid and coupling step `step` (s) in place of the step of the
/// description. A coupling step shorter than 1e-6 fluid steps does not advance the fluid
/// (`AdvanceCFD`), so a test that steps by 1e-12 s builds with that step.
fn drop_setup_at(pose: Pose, step: Option<f64>) -> Drop {
    use chrono_rs::mbs_yaml::fsi::FluidModel;
    use chrono_rs::physics::{Body, System};
    use chrono_rs::sph::problem::RigidBody;
    use chrono_rs::sph::run::Config;
    let f = sphere_drop();
    let FluidModel::Sph(d) = f.fluid_model else {
        panic!("sphere_drop is an SPH case")
    };
    let (mut p, props) = Problem::from_description(&d).unwrap();
    let (name, mb) = &f.mbs.bodies[0];
    let (_, geometry) = f.bodies.iter().find(|(n, _)| n == name).unwrap();
    let radius = geometry.coll_spheres[0].radius;
    let mut system = System::new(f.gravity);
    let mut body = Body::new(mb.mass, pose.com).unwrap();
    body.inertia = mb.inertia_moments;
    body.orientation = pose.rot;
    body.reference_to_com = pose.reference_to_com;
    let id = system.add_body(body);
    let shapes = vec![Shape::Sphere {
        center: geometry.coll_spheres[0].pos + pose.center,
        radius,
    }];
    let config = Config::from_description(&d, &props).unwrap();
    let bodies = [RigidBody {
        id,
        shapes,
        check_embedded: true,
    }];
    let s = p
        .build_fsi(
            &mut system,
            &bodies,
            &props,
            config,
            step.unwrap_or(d.time_step),
        )
        .unwrap();
    Drop {
        s,
        system,
        id,
        config,
        gravity: f.gravity,
        rho0: props.density,
        d0: p.spacing(),
        radius,
        d: *d,
    }
}

/// sphere_drop of data/yaml/fsi built from its description and handed to the running fluid and
/// coupling for 20 steps of its time step. The sphere starts submerged (center at z = 0.6 m)
/// instead of 0.18 m above the free surface, so that it is in the fluid during the 20 steps.
///
/// Tolerances, declared before the comparison: the particle mass equals `rho0 / sum W` of the
/// compared kernel to 1e-15 relative; the Shepard density of an interior particle on the initial
/// lattice equals the rest density to 1e-12 relative (the lattice and the mass use the same sum);
/// no particle lies within the sphere; the particle count is constant and the densities stay
/// finite; the vertical load is positive and below the buoyancy of the sphere. The body load
/// itself is compared with the compared kernels in
/// `sphere_drop_first_load_matches_the_compared_kernels`.
#[test]
fn sphere_drop_runs_twenty_steps_with_the_sphere_in_the_fluid() {
    use chrono_rs::sph::problem::marker_mass;
    let mut dr = drop_setup(0.6);
    let (config, step, rho0, d0, radius) = (dr.config, dr.d.time_step, dr.rho0, dr.d0, dr.radius);
    let mass = marker_mass(config.kernel, d0, config.h, rho0).unwrap();
    assert_eq!(dr.s.fsi.fluid().marker_mass(), mass);
    let lattice: f64 = (-10..=10)
        .flat_map(|i| (-10..=10).flat_map(move |j| (-10..=10).map(move |k| (i, j, k))))
        .map(|(i, j, k)| {
            let r = d0 * f64::from(i * i + j * j + k * k).sqrt();
            config.kernel.value(r, config.h)
        })
        .sum();
    assert!((mass * lattice / rho0 - 1.).abs() < 1e-15);
    // Shepard density of a particle far from walls, body and surface.
    let sph: Vec<Vec3> = dr.particles().iter().map(|q| q.0).collect();
    let center = Vec3::new(0.2, 0.2, 0.4);
    let i = (0..sph.len())
        .min_by(|&a, &b| {
            let da = (sph[a] - center).norm();
            let db = (sph[b] - center).norm();
            da.total_cmp(&db)
        })
        .unwrap();
    let xi = sph[i];
    let shepard: f64 = sph
        .iter()
        .map(|&x| mass * config.kernel.value((x - xi).norm(), config.h))
        .sum();
    assert!((shepard / rho0 - 1.).abs() < 1e-12, "{shepard}");
    // The sphere took the place of particles.
    let c = Vec3::new(0., 0., 0.6);
    assert!(dr.s.removed[0] > 0);
    assert!(sph.iter().all(|&x| (x - c).norm() > radius));
    let n0 = sph.len();
    for _ in 0..20 {
        dr.s.fsi.step(&mut dr.system, step).unwrap();
    }
    assert_eq!(dr.particles().len(), n0);
    assert!(dr.particles().iter().all(|q| q.1.is_finite()));
    let (force, _) = dr.s.fsi.body_load(0).unwrap();
    let buoyancy = rho0 * dr.gravity.z.abs() * 4. / 3. * std::f64::consts::PI * radius.powi(3);
    println!("force after 20 steps {force:?}, buoyancy {buoyancy}");
    assert!(force.z > 0. && force.z < buoyancy, "{force:?}");
    assert!(dr.system.body(dr.id).unwrap().position.z > 0.6 - 1e-3);
    assert_eq!(dr.s.fsi.fluid().time(), dr.system.time());
}

/// Force (N) and torque about the center of mass (N m) on the body of `dr` from the compared
/// kernels: the Adami state of the body markers (`sph::boundary::apply`, CfdAdamiBC_D) and the
/// rates of `sph::cfd::rhs` (CfdCalcRHS_D), summed as `markerMass * derivVel` over the body
/// markers as SphBceManager.cu:418 sums them, at the initial state.
fn kernel_load(dr: &Drop, center: Vec3) -> (Vec3, Vec3) {
    kernel_load_with(dr, center, None)
}

/// The load of the compared kernels on the particles of the hand-off: with `None` the
/// equation-of-state pressure of each particle density (the state of the midpoint evaluation,
/// whose load the hand-off reports), with `Some(zero_height)` the initial particle pressure of
/// DepthPressurePropertiesCallback (`rho0 g (zero_height - z)`, the pressure that the C++ hands to
/// AddSphParticle and the first evaluation reads).
fn kernel_load_with(dr: &Drop, center: Vec3, depth_pressure: Option<f64>) -> (Vec3, Vec3) {
    use chrono_rs::sph::boundary::{self, Markers, Method, Problem as Physics};
    use chrono_rs::sph::cfd::{self, State};
    let (config, d) = (dr.config, &dr.d);
    let marker_mass = dr.s.fsi.fluid().marker_mass();
    let (gravity, rho0, d0, radius) = (dr.gravity, dr.rho0, dr.d0, dr.radius);
    let com = dr.system.body(dr.id).unwrap().position;
    let support = 2. * config.h;
    // The body markers and the particles within two supports of the sphere.
    let mut pos = Vec::new();
    let mut rpm = Vec::new();
    let mu0 = d.fluid_props.viscosity;
    for (position, density, _) in dr.particles() {
        if (position - center).norm() < radius + 2. * support {
            // The midpoint evaluation of the hand-off takes the equation-of-state pressure of
            // the density, as DensityEulerStep sets it in the half step.
            let pressure = depth_pressure.map_or_else(
                || {
                    config
                        .eos
                        .pressure(density, rho0, d.sph.max_velocity * 10., 0.)
                },
                |zero| rho0 * gravity.z.abs() * (zero - position.z),
            );
            pos.push(position);
            rpm.push([density, pressure, mu0, -1.]);
        }
    }
    let first_body = pos.len();
    for &x in dr.body_markers() {
        pos.push(x);
        rpm.push([rho0, 0., mu0, 1.]);
    }
    let n = pos.len();
    let mut start = vec![0u32];
    let mut list = Vec::new();
    for i in 0..n {
        list.push(i as u32);
        for j in 0..n {
            if j != i && (pos[i] - pos[j]).norm() < support {
                list.push(j as u32);
            }
        }
        start.push(list.len() as u32);
    }
    let zero = vec![Vec3::ZERO; n];
    let bp = boundary::Params {
        kernel: config.kernel,
        h: config.h,
        h_multiplier: 2.,
        eps_min_dis: d.sph.min_distance_coefficient,
        gravity,
        eos: config.eos,
        rho0,
        sound_speed: 10. * d.sph.max_velocity,
        base_pressure: 0.,
        periods: Vec3::ZERO,
    };
    let markers = Markers {
        position: &pos,
        velocity: &zero,
        rho_pres_mu: &rpm,
        tau_diag: &zero,
        tau_off: &zero,
        acceleration: &zero,
    };
    let out = boundary::apply(&bp, Method::Adami, Physics::Cfd, &markers, &start, &list).unwrap();
    let mut vel = zero.clone();
    for i in first_body..n {
        rpm[i][0] = out[i].density;
        rpm[i][1] = out[i].pressure;
        vel[i] = out[i].velocity;
    }
    let cp = cfd::Params {
        kernel: config.kernel,
        viscosity: config.viscosity,
        use_delta_sph: d.sph.use_delta_sph,
        consistent_gradient: false,
        consistent_laplacian: false,
        h: config.h,
        h_multiplier: 2.,
        marker_mass,
        volume0: d0 * d0 * d0,
        rho0,
        mu0,
        sound_speed: 10. * d.sph.max_velocity,
        density_delta: d.sph.delta_sph_coefficient,
        eps_min_dis: d.sph.min_distance_coefficient,
        artificial_viscosity: d.sph.artificial_viscosity,
        free_surface_threshold: 0.8,
        gravity,
        body_force: Vec3::ZERO,
        periods: Vec3::ZERO,
    };
    let state = State {
        position: &pos,
        velocity: &vel,
        rho_pres_mu: &rpm,
    };
    let (mut force, mut torque) = (Vec3::ZERO, Vec3::ZERO);
    for (i, &x) in pos.iter().enumerate().skip(first_body) {
        let a = cfd::rhs(&cp, &state, &start, &list, i)
            .unwrap()
            .deriv_vel_rho;
        let f = Vec3::new(a[0], a[1], a[2]) * marker_mass;
        force += f;
        torque += (x - com).cross(f);
    }
    (force, torque)
}

/// `build_fsi` hands each particle the state of DepthPressurePropertiesCallback, as
/// ChFsiFluidSystemSPH::AddSPHParticle passes `props_cb->p0` to FsiDataManager::AddSphParticle:
/// the pressure is `rho0 g (zero_height - z)`, not the equation-of-state pressure of the density
/// (6679 Pa against 6615 Pa at z = 0.525 m for sphere_drop). Exact: one product and one sum.
#[test]
fn build_fsi_hands_each_particle_the_depth_pressure() {
    use chrono_rs::mbs_yaml::fsi::FluidModel;
    let dr = drop_setup(0.6);
    let FluidModel::Sph(d) = sphere_drop().fluid_model else {
        panic!("sphere_drop is an SPH case")
    };
    let (_, props) = Problem::from_description(&d).unwrap();
    let zero = props.zero_height.unwrap();
    let particles = dr.particles();
    assert!(!particles.is_empty());
    for (p, density, pressure) in particles {
        let depth = props.density * props.gravity.z.abs() * (zero - p.z);
        let st = props.state(p).unwrap();
        assert_eq!(st.pressure, depth);
        assert_eq!(pressure, depth, "particle at {p:?}");
        assert_eq!(density, st.density, "particle at {p:?}");
    }
}

/// The body load of the first step against [kernel_load]. The step lasts 1e-12 s, so the state
/// that the fluid uses is the initial one to about 1e-12 relative.
///
/// Tolerance, declared before the comparison: 1e-9 relative to the magnitude of the load (the
/// fluid sums the pairs in another order; measured 2.4e-11).
#[test]
fn sphere_drop_first_load_matches_the_compared_kernels() {
    let mut dr = drop_setup_at(
        Pose {
            com: Vec3::new(0., 0., 0.6),
            rot: Quat::IDENTITY,
            reference_to_com: Frame::IDENTITY,
            center: Vec3::ZERO,
        },
        Some(1e-12),
    );
    let (expected, _) = kernel_load(&dr, Vec3::new(0., 0., 0.6));
    dr.s.fsi.step(&mut dr.system, 1e-12).unwrap();
    let (got, _) = dr.s.fsi.body_load(0).unwrap();
    let error = (got - expected).norm() / expected.norm();
    println!("first load {got:?}, kernels {expected:?}, relative difference {error}");
    assert!(error < 1e-9, "{got:?} against {expected:?}");
}

/// The first force evaluation of the explicit step that `build_fsi` hands the description to
/// (sph::run, the fluid and solver settings of sphere_drop, d0 = 0.025 m, h = d0, sphere center at
/// z = 0.6 m), whose step `sph_run.rs` replays against the real kernels: its body load equals the
/// compared kernels of [kernel_load_with] started from the initial pressure of
/// DepthPressurePropertiesCallback, 39 % of the buoyancy. It is far below the buoyancy:
/// ProcessBody clears the fluid within one spacing of the sphere surface, so the fluid starts one
/// to two spacings off the outer body markers (the test checks the gap), at the edge of the
/// kernel support of 2h. The coupling reports the load of the last evaluation of the step, as
/// OnExchangeSolidForces reports the rates of the last force evaluation.
///
/// Tolerance, declared before the comparison: 1e-9 relative, as the comparison above (measured
/// difference printed); the reported load is the recorded one, bit for bit.
#[test]
fn sphere_drop_first_load_of_the_explicit_step_matches_the_kernels() {
    use chrono_rs::mbs_yaml::fsi::FluidModel;
    let mut dr = drop_setup_at(
        Pose {
            com: Vec3::new(0., 0., 0.6),
            rot: Quat::IDENTITY,
            reference_to_com: Frame::IDENTITY,
            center: Vec3::ZERO,
        },
        Some(1e-12),
    );
    let FluidModel::Sph(d) = sphere_drop().fluid_model else {
        panic!("sphere_drop is an SPH case")
    };
    let (_, props) = Problem::from_description(&d).unwrap();
    let zero = props.zero_height.unwrap();
    let center = Vec3::new(0., 0., 0.6);
    let (expected, _) = kernel_load_with(&dr, center, Some(zero));
    let gap = dr
        .particles()
        .iter()
        .map(|q| (q.0 - center).norm() - dr.radius)
        .fold(f64::INFINITY, f64::min);
    println!(
        "gap between the fluid and the sphere surface {gap} m, d0 {} m",
        dr.d0
    );
    assert!(gap >= dr.d0 && gap < 2. * dr.d0);
    let mut fluid = dr.s.fsi.fluid().clone();
    let rec = fluid.step_recorded(1e-12).unwrap();
    let (got, _) = rec.loads[0][0];
    let error = (got - expected).norm() / expected.norm();
    let buoyancy =
        dr.rho0 * dr.gravity.z.abs() * 4. / 3. * std::f64::consts::PI * dr.radius.powi(3);
    println!(
        "explicit step first load {got:?} ({:.3} of the buoyancy), kernels with the depth pressure \
         {expected:?} (relative difference {error})",
        got.z / buoyancy
    );
    assert!(error < 1e-9, "{got:?} against {expected:?}");
    dr.s.fsi.step(&mut dr.system, 1e-12).unwrap();
    assert_eq!(dr.s.fsi.body_load(0), Some(rec.loads[1][0]));
}

/// FsiSystem::body_load reports the torque about the center of mass. The sphere sits 0.05 m off the
/// body reference frame, which is itself off the center of mass and rotated, so the torque about
/// the reference point, the torque about the sphere center and the torque about the center of
/// mass differ.
///
/// Tolerance, declared before the comparison: 1e-9 relative to |r x F| with r the offset of the
/// sphere center from the center of mass (measured differences are printed).
#[test]
fn sphere_drop_torque_is_about_the_center_of_mass() {
    let rot = Quat::from_axis_angle(Vec3::new(0.3, -1., 0.5).normalized(), 0.7);
    let reference_to_com = Frame::new(
        Vec3::new(0.03, -0.02, 0.01),
        Quat::from_axis_angle(Vec3::new(1., 0., 0.), 0.4),
    );
    let com = Vec3::new(0.01, 0.02, 0.6);
    let offset = Vec3::new(0.05, 0., 0.);
    let mut dr = drop_setup_at(
        Pose {
            com,
            rot,
            reference_to_com,
            center: offset,
        },
        Some(1e-12),
    );
    let reference = Frame::new(com, rot).transform_point(reference_to_com.position);
    let ref_rot = rot * reference_to_com.rotation;
    let center = reference + ref_rot.rotate(offset);
    // The markers lie around the sphere center (the polar rings are not symmetric to the bit).
    let markers = dr.body_markers();
    let mean = markers.iter().fold(Vec3::ZERO, |a, &p| a + p) / markers.len() as f64;
    println!(
        "mean marker offset from the sphere center {}",
        (mean - center).norm()
    );
    assert!((mean - center).norm() < 0.1 * dr.d0);
    let (force, torque) = kernel_load(&dr, center);
    dr.s.fsi.step(&mut dr.system, 1e-12).unwrap();
    let (load_force, load_torque) = dr.s.fsi.body_load(0).unwrap();
    let scale = (center - com).cross(force).norm();
    let about_ref = torque - (reference - com).cross(force);
    let error = (load_torque - torque).norm() / scale;
    println!(
        "torque {load_torque:?}, kernels {torque:?} (about REF {about_ref:?}), relative difference {error}"
    );
    assert!(scale > 0.1);
    assert!((about_ref - torque).norm() > 0.1 * scale);
    assert!(error < 1e-9, "{load_torque:?} against {torque:?}");
    assert!((load_force - force).norm() < 1e-9 * force.norm());
}

/// `FsiDescription::sph_system` (ChParserFsiYAML::CreateFsiSystem) on the SPH wrappers of
/// `data/yaml/fsi`: check particle counts for three rigid-body cases and the reasons for
/// refusing unsupported settings. In sphere_drop the sphere starts 0.18 m
/// above the free surface and falls freely in
/// the first steps (no load), with the gravity of the wrapper. Exact up to 1e-12 m/s: the
/// coupled multibody step with no fluid load is the free fall of the step.
#[test]
fn fsi_wrappers_build_their_coupled_systems() {
    use chrono_rs::mbs_yaml::{fsi::FsiDescription, sph::ReadOptions};
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/yaml/fsi");
    let mut outcomes = Vec::new();
    for case in std::fs::read_dir(root).unwrap() {
        let dir = case.unwrap().path();
        for file in std::fs::read_dir(&dir).unwrap() {
            let path = file.unwrap().path();
            let name = path.file_name().unwrap().to_str().unwrap().to_owned();
            if !name.starts_with("fsi_") {
                continue;
            }
            let folder = dir.to_str().unwrap().to_owned();
            // The original 0.025 m tank exceeds the particle limit. The parser tests use the unmodified
            // file. For the coupled build use the same 0.1 m spacing as sph_wavetank.mjs.
            let read = |n: &str| {
                let file = std::fs::read_to_string(format!("{folder}/{n}")).ok()?;
                Some(if name == "fsi_wave_tank.yaml" && n == "sph_solver.yaml" {
                    file.replace("initial_spacing: 0.025", "initial_spacing: 0.1")
                } else {
                    file
                })
            };
            let text = read(&name).unwrap();
            let d = FsiDescription::load_with(
                &text,
                &read,
                &folder,
                &|n| std::path::Path::new(&format!("{folder}/{n}")).exists(),
                ReadOptions::default(),
            );
            let result = match d {
                Ok(d) => d
                    .sph_system()
                    .map(|s| s.fsi.fluid().state().position.len())
                    .map_err(|e| e.to_string()),
                Err(e) => Err(e.to_string()),
            };
            println!("{name}: {result:?}");
            outcomes.push((name, result));
        }
    }
    outcomes.sort();
    let reason = |file: &str| {
        let (_, r) = outcomes.iter().find(|(n, _)| n == file).unwrap();
        r.clone().err().unwrap_or_default()
    };
    // Regression counts for the coupled models with compound or offset
    // contact shapes. The separate grid tests above use the C++ reference.
    for (file, count) in [
        ("fsi_dam_break.yaml", 26_480),
        ("fsi_baffle_flow.yaml", 102_528),
        ("fsi_cylinder_drop.yaml", 92_220),
        ("fsi_wave_tank.yaml", 9_828),
        ("fsi_flexible_cable_cfd.yaml", 52_081),
        ("fsi_flexible_cable_crm.yaml", 344_511),
        ("fsi_flexible_cable_shaking_tank.yaml", 46_494),
    ] {
        let (_, result) = outcomes.iter().find(|(name, _)| name == file).unwrap();
        assert_eq!(result, &Ok(count), "{file}");
    }
    for f in ["fsi_sphere_decay.yaml", "fsi_sphere_regular_waves.yaml"] {
        assert!(reason(f).contains("not an SPH fluid"), "{f}");
    }
    // sphere_drop builds: the sphere falls freely while it is above the free surface.
    let d = sphere_drop();
    let mut s = d.sph_system().unwrap();
    assert_eq!(s.bodies, [("object".to_owned(), 0)]);
    assert!(s.removed[0] == 0);
    assert!(s.system.body(s.ground).unwrap().fixed);
    let z0 = s.system.body(0).unwrap().position.z;
    for _ in 0..2 {
        s.fsi.step(&mut s.system, s.step).unwrap();
    }
    let t = 2. * s.step;
    let b = s.system.body(0).unwrap();
    assert!(
        (b.velocity.z - d.gravity.z * t).abs() < 1e-12,
        "{:?}",
        b.velocity
    );
    assert!(b.position.z < z0);
    assert_eq!(s.fsi.body_load(0), Some((Vec3::ZERO, Vec3::ZERO)));
}

#[test]
fn full_size_rigid_wrappers_take_their_first_coupled_step() {
    use chrono_rs::mbs_yaml::{fsi::FsiDescription, sph::ReadOptions};
    // The unedited YAML grids determine the first particle, first solid marker
    // and center pressure. The cylinder starts above the free surface, so the
    // first solid velocity follows gravity alone. The baffles are fixed.
    for (name, fluid, wall, total, particle, solid, pressure, speed, dt) in [
        (
            "dam_break",
            16_731,
            9_735,
            26_480,
            Vec3::new(-5.9, -0.5, 0.),
            Vec3::new(1., 0., 0.2),
            18620.,
            -4.9e-4,
            5e-5,
        ),
        (
            "baffle_flow",
            25_515,
            68_103,
            102_528,
            Vec3::new(-0.26, -0.4, 0.),
            Vec3::new(-0.05, 0.25, 0.),
            1234.8,
            0.,
            1e-4,
        ),
        (
            "cylinder_drop",
            53_361,
            38_100,
            92_220,
            Vec3::new(-0.4, -0.4, 0.),
            Vec3::new(-0.1, 0., 1.335),
            5880.,
            -9.8e-4,
            1e-4,
        ),
    ] {
        let dir = format!("{}/../data/yaml/fsi/{name}", env!("CARGO_MANIFEST_DIR"));
        let read = |file: &str| std::fs::read_to_string(format!("{dir}/{file}")).ok();
        let text = read(&format!("fsi_{name}.yaml")).unwrap();
        let d = FsiDescription::load_with(
            &text,
            &read,
            &dir,
            &|file| read(file).is_some(),
            ReadOptions::default(),
        )
        .unwrap();
        let mut x = d.sph_system().unwrap();
        assert_eq!(x.step, dt);
        let f = x.fsi.fluid();
        assert_eq!((f.num_fluid(), f.num_wall()), (fluid, wall));
        let a = f.state();
        assert_eq!(a.position.len(), total);
        assert!((a.position[0] - particle).norm() < 1e-12);
        assert!((a.position[fluid + wall] - solid).norm() < 1e-12);
        assert!((a.rho_pres_mu[fluid / 2][1] - pressure).abs() < 1e-10);
        for i in 0..x.bodies.len() {
            assert_eq!(x.fsi.body_load(i), Some((Vec3::ZERO, Vec3::ZERO)));
        }
        x.fsi.step(&mut x.system, x.step).unwrap();
        assert_eq!(x.system.time(), x.step);
        let a = x.fsi.fluid().state();
        assert_eq!(a.position.len(), total);
        assert!(a.position.iter().chain(&a.velocity).all(|v| v.is_finite()));
        assert!(a.rho_pres_mu.iter().flatten().all(|x| x.is_finite()));
        for (i, &(_, id)) in x.bodies.iter().enumerate() {
            let (force, torque) = x.fsi.body_load(i).unwrap();
            assert!(force.is_finite() && torque.is_finite());
            assert!((x.system.bodies()[id].velocity - speed * Vec3::Z).norm() < 1e-12);
            if name != "baffle_flow" {
                assert_eq!((force, torque), (Vec3::ZERO, Vec3::ZERO));
            }
        }
    }
}
