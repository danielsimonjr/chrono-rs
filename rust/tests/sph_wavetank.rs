//! Replays sph-wavetank.csv: the wave tank, the body meshes, the FEA surfaces, the marker files and the verbose text of
//! the real ChFsiProblemSPH member functions, and the wave makers moved by the real motors in a ChSystemNSC. Counts, grid
//! points and texts agree exactly, positions within 1e-12 max(1, |reference|). The motor steps are direct solves of a
//! constrained body in both codes: 1e-11 in position, 1e-9 in velocity (the position error over the step of 0.01 s).
use chrono_rs::{
    bce::{CablePattern, CableSegment, ShellPattern, ShellTriangle},
    functions::ScalarFunction,
    geometry::IntAabb,
    math::{Frame, Quat, Vec3},
    mbs_yaml::sph::{SphDescription, WaveTank as TankDescription},
    mbs_yaml::utils::FunctionSpec,
    physics::{Body, System},
    sph::{
        dynamics::Marker,
        problem::{
            BcType, Beach, BodyMesh, Error, FeaSurface, Grid, Markers, ParticleProperties, Problem,
            RigidBody, Shape, WaveTank, WavemakerType, MAX_POINTS,
        },
        relocator::{move_aabb_to_aabb, DefaultProperties},
        run::{Config, Integrator, System as Fluid},
        splashsurf::{particle_file_json, Splashsurf},
    },
};
use std::{collections::BTreeMap, f64::consts::TAU, rc::Rc};

#[path = "common/sph_replay.rs"]
mod common;
use common::{vec3, Replay};

const CSV: &str = include_str!("sph-wavetank.csv");
const GRAVITY: Vec3 = Vec3::new(0., 0., -9.81);
static CHECK: Replay = Replay::new(1e-12);

type Rows = Vec<Vec<f64>>;

fn cases() -> BTreeMap<usize, Vec<(i32, Vec<f64>)>> {
    let mut cases: BTreeMap<_, Vec<_>> = BTreeMap::new();
    for r in common::rows(CSV) {
        let case = cases.entry(r[1] as usize).or_default();
        case.push((r[0] as i32, r[2..].to_vec()));
    }
    cases
}

fn of(case: &[(i32, Vec<f64>)], tag: i32) -> Rows {
    let rows = case.iter().filter(|r| r.0 == tag);
    rows.map(|r| r.1.clone()).collect()
}

fn text(codes: &[f64]) -> String {
    String::from_utf8(codes.iter().map(|&c| c as u8).collect()).unwrap()
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

/// ChFunctionSine after a delay, without a derivative of its own.
fn actuation(r: &[f64]) -> Rc<dyn ScalarFunction> {
    let [amplitude, frequency, phase, shift, delay] = <[f64; 5]>::try_from(r).unwrap();
    Rc::new(move |t: f64| {
        if t >= delay {
            amplitude * (phase + (t - delay) * (frequency * TAU)).sin() + shift
        } else {
            0.
        }
    })
}

fn profile(points: Vec<f64>) -> impl Fn(f64) -> f64 {
    move |x| {
        let p = points.as_chunks::<2>().0;
        let i = p.iter().rposition(|q| q[0] <= x).unwrap_or(0);
        match (p[i], p.get(i + 1)) {
            ([x0, y0], Some([x1, y1])) => y0 + (x - x0) * (y1 - y0) / (x1 - x0),
            ([_, y0], None) => y0,
        }
    }
}

fn near(a: Vec3, b: &[f64], what: &str) {
    for (a, b) in [a.x, a.y, a.z].into_iter().zip(b) {
        CHECK.close(a, *b, what);
    }
}

fn compare_markers(c: usize, case: &[(i32, Vec<f64>)], p: &Problem, m: &Markers) {
    let s = &of(case, 19)[0];
    assert_eq!([m.sph.len() as f64, m.bce.len() as f64], s[..2], "case {c}");
    let (a, b) = p.offsets();
    let boxes = [m.sph_aabb, m.aabb, m.domain].map(|b| [b.min, b.max]);
    // A problem without walls keeps a zero offset in both codes.
    for (i, v) in [a, b]
        .into_iter()
        .chain(boxes.into_iter().flatten())
        .enumerate()
    {
        near(v, &s[2 + 3 * i..], &format!("case {c} summary {i}"));
    }
    assert_eq!(m.bc.map(|b| f64::from(b as u8)), s[26..29], "case {c}");
    let sets = [
        (20, p.sph_points().collect::<Vec<_>>(), &m.sph),
        (21, p.bce_points().collect(), &m.bce),
    ];
    for (tag, grid, points) in sets {
        let rows = of(case, tag);
        assert_eq!(rows.len(), grid.len(), "case {c} tag {tag}");
        for ((r, g), x) in rows.iter().zip(grid).zip(points) {
            assert_eq!(g.map(f64::from), r[..3], "case {c} tag {tag}");
            near(*x, &r[3..], &format!("case {c} tag {tag}"));
        }
    }
}

fn wave_tank<'a>(
    r: &[f64],
    depth_profile: &'a dyn Fn(f64) -> f64,
    has_profile: bool,
) -> WaveTank<'a> {
    WaveTank {
        kind: if r[0] == 0. {
            WavemakerType::Piston
        } else {
            WavemakerType::Flap
        },
        pos: vec3(&r[1..]),
        size: vec3(&r[4..]),
        depth: r[7],
        periodic: r[8] != 0.,
        end_wall: r[9] != 0.,
        profile: has_profile.then_some(depth_profile),
    }
}

/// The problem of a case after its constructions, verbose.
fn construct(case: &[(i32, Vec<f64>)]) -> Problem {
    let h = &of(case, 1)[0];
    let grid = if h[0] == 0. {
        Grid::Cartesian
    } else {
        Grid::Cylindrical
    };
    let mut p = Problem::new(grid, h[1], h[2] as usize).unwrap();
    p.set_verbose(true);
    p.set_compiled_quirks(true);
    for op in of(case, 2) {
        let a = &op[1..];
        match op[0] as i32 {
            0 => p
                .construct_box(vec3(a), vec3(&a[3..]), a[6] as i32)
                .unwrap(),
            3 => p
                .construct_cylinder(a[0], a[1], a[2], vec3(&a[3..]), a[6] as i32)
                .unwrap(),
            7 => {
                let bottom = profile(a[10..].to_vec());
                let tank = wave_tank(a, &bottom, a.len() > 10);
                let law = actuation(&of(case, 3)[0]);
                p.construct_wave_tank(&tank, law).unwrap();
            }
            _ => {
                let files = of(case, 15);
                let [sph, bce] = [0, 1].map(|i| text(&files[i][1..]));
                p.construct_points(("a.csv", &sph), ("b.csv", &bce), vec3(a), a[3] != 0.)
                    .unwrap();
            }
        }
    }
    p
}

/// The bodies of a case in a multibody system, with their meshes in the problem.
fn bodies(case: &[(i32, Vec<f64>)], p: &mut Problem) -> (System, Vec<RigidBody>) {
    let mut system = System::new(GRAVITY);
    let mut list: Vec<RigidBody> = Vec::new();
    let mut i = 0;
    while i < case.len() {
        let (tag, r) = &case[i];
        i += 1;
        match tag {
            6 => {
                let com = Frame::new(vec3(&r[9..]), quat(&r[12..]));
                let reference = Frame::new(vec3(r), quat(&r[3..]));
                let at = reference * com;
                let mut body = Body::new(1., at.position).unwrap();
                body.orientation = at.rotation;
                body.reference_to_com = com.inverse();
                p.name_body(list.len(), &format!("body{}", list.len()));
                list.push(RigidBody {
                    id: system.add_body(body),
                    shapes: Vec::new(),
                    check_embedded: r[7] != 0.,
                });
            }
            7 => {
                let (center, rot) = (vec3(&r[1..]), quat(&r[4..]));
                list.last_mut().unwrap().shapes.push(if r[0] == 0. {
                    Shape::Sphere {
                        center,
                        radius: r[8],
                    }
                } else {
                    Shape::Box {
                        center,
                        rot,
                        dims: vec3(&r[8..]),
                    }
                });
            }
            8 => {
                let (nv, nf) = (r[0] as usize, r[1] as usize);
                let row = |k: usize| &case[i + k].1;
                let vertices: Vec<Vec3> = (0..nv).map(|k| vec3(row(k))).collect();
                let faces: Vec<[usize; 3]> = (nv..nv + nf)
                    .map(|k| [0, 1, 2].map(|j| row(k)[j] as usize))
                    .collect();
                let mesh =
                    BodyMesh::new(&vertices, &faces, vec3(&r[2..]), 1., Frame::IDENTITY).unwrap();
                p.add_body_mesh(list.len() - 1, mesh);
                i += nv + nf;
            }
            _ => {}
        }
    }
    (system, list)
}

fn surface(case: &[(i32, Vec<f64>)]) -> Option<(FeaSurface, bool)> {
    let rows = of(case, 11);
    let r = rows.first()?;
    let nodes = of(case, 12).iter().map(|v| vec3(v)).collect();
    let surface = if r[0] == 1. {
        FeaSurface::Cable {
            nodes,
            segments: of(case, 13)
                .iter()
                .map(|s| CableSegment {
                    nodes: [s[0] as usize, s[1] as usize],
                    owns: [s[2] != 0., s[3] != 0.],
                })
                .collect(),
            pattern: [CablePattern::Full, CablePattern::Star][r[1] as usize],
            average: r[3] != 0.,
            remove_center: false,
        }
    } else {
        FeaSurface::Shell {
            nodes,
            triangles: of(case, 14)
                .iter()
                .map(|t| ShellTriangle {
                    nodes: [0, 1, 2].map(|i| t[i] as usize),
                    owns_node: [3, 4, 5].map(|i| t[i] != 0.),
                    owns_edge: [6, 7, 8].map(|i| t[i] != 0.),
                })
                .collect(),
            pattern: [
                ShellPattern::Centered,
                ShellPattern::Outward,
                ShellPattern::Inward,
            ][r[1] as usize],
            remove_center: false,
        }
    };
    Some((surface, r[4] != 0.))
}

fn clean(text: &str) -> Vec<String> {
    let number = |t: &str| match t.parse::<f64>() {
        Ok(x) if x.abs() < 1e-12 => "0".to_owned(),
        _ => t.to_owned(),
    };
    text.lines()
        .map(|l| l.split("  ").map(number).collect::<Vec<_>>().join("  "))
        .collect()
}

fn compare_texts(c: usize, case: &[(i32, Vec<f64>)], p: &Problem) {
    let mut log = p.log().to_owned();
    // The generator puts its surface into the fluid itself, so its text lacks the line of `AddFeaSurface`,
    // which fsi_interface.rs replays (rows 12).
    if let Some(r) = of(case, 11).first() {
        let kind = if r[0] == 1. { "segments" } else { "faces" };
        let line = format!("Add FEA surface with {} {kind}\n", r[6]);
        assert_eq!(log.matches(&line).count(), 1, "case {c}");
        log = log.replace(&line, "");
    }
    assert_eq!(log, text(&of(case, 22)[0]), "case {c}");
    let files = p.initial_marker_files();
    for r in of(case, 23) {
        let which = r[0] as usize;
        // The C++ takes the body markers to absolute coordinates and back: a zero can print as
        // round-off. Below 1e-12 m a number counts as zero in both texts; all others agree exactly.
        assert_eq!(
            clean(&files[which]),
            clean(&text(&r[1..])),
            "case {c} file {which}"
        );
    }
}

fn properties() -> ParticleProperties {
    ParticleProperties {
        density: 1000.,
        viscosity: 1e-3,
        sound_speed: 10.,
        gravity: GRAVITY,
        zero_height: None,
        velocity: None,
        mcc_spacing: None,
        base_pressure: 0.,
    }
}

fn config(spacing: f64) -> Config {
    let mut d = SphDescription::default();
    d.sph.initial_spacing = spacing;
    Config {
        integrator: Integrator::Euler,
        ..Config::from_description(&d, &properties()).unwrap()
    }
}

#[test]
fn problems_with_solids_match_the_compiled_grids() {
    let mut thrown = 0;
    for (c, case) in cases() {
        if c < 3 {
            continue;
        }
        let mut p = construct(&case);
        let (system, list) = bodies(&case, &mut p);
        if let Some((s, check)) = surface(&case) {
            p.add_fea_surface(s, check);
        }
        let placed = p.place_bodies(&system, &list).unwrap();
        let before = p.clone();
        let prepared = p.prepare(&placed);
        if of(&case, 16)[0][0] == 1. {
            assert_eq!(prepared.err(), Some(Error::NotWatertight), "case {c}");
            assert_eq!(p, before, "case {c}");
            thrown += 1;
            continue;
        }
        let prepared = prepared.unwrap();
        compare_markers(c, &case, &p, &prepared.markers);
        compare_texts(c, &case, &p);
        for r in of(&case, 17) {
            assert_eq!(prepared.bodies[r[0] as usize].len() as f64, r[1]);
        }
    }
    assert_eq!(thrown, 4);
    println!("largest relative error {:e}", CHECK.largest());
}

#[test]
fn wave_tanks_match_the_compiled_problem() {
    for (c, case) in cases().into_iter().take(3) {
        let mut p = construct(&case);
        let w = p.wavemaker().unwrap();
        let r = &of(&case, 4)[0];
        near(w.size, r, "size");
        near(w.pos, &r[3..], "position");
        near(w.motor.position, &r[6..], "motor");
        let q = w.motor.rotation;
        for (a, b) in [q.w, q.x, q.y, q.z].into_iter().zip(&r[9..]) {
            CHECK.close(a, *b, "motor axes");
        }
        // The fluid system holds the wave maker as an FSI body, moved by its motor.
        let mut system = System::new(GRAVITY);
        let spare = system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let setup = p
            .build_fsi(&mut system, &[], &properties(), config(p.spacing()), 1e-4)
            .unwrap_or_else(|e| panic!("case {c}: {e:?}"));
        compare_markers(c, &case, &p, &p.initialize().unwrap());
        compare_texts(c, &case, &p);
        let (mut fsi, id) = (setup.fsi, setup.wavemaker.unwrap());
        let count = &of(&case, 17)[0];
        assert_eq!(fsi.fsi_body(id), Some(0));
        assert_eq!(
            fsi.fluid().num_body_markers(0).map(|n| n as f64),
            Some(count[1])
        );
        assert_eq!(fsi.fsi_body(spare), None);
        assert_eq!(fsi.fluid().num_body_markers(1), None);
        if c == 1 {
            // The flap starts 0.079 rad off its function: wave_makers_follow_the_compiled_motors.
            continue;
        }
        let law = actuation(&of(&case, 3)[0]);
        for _ in 0..3 {
            // DoStepDynamics of the problem: FsiSystem::step.
            fsi.step(&mut system, 1e-4).unwrap();
            let b = system.body(id).unwrap();
            let x = b.position.x - w.pos.x;
            assert!(
                (x - law.value(system.time())).abs() < 1e-10,
                "case {c}: {x}"
            );
        }
    }
}

#[test]
fn wave_makers_follow_the_compiled_motors() {
    let (position, velocity) = (Replay::new(1e-11), Replay::new(1e-9));
    for (_, case) in cases().into_iter().take(3) {
        let w = construct(&case).wavemaker().unwrap();
        let mut system = System::new(GRAVITY);
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        let ground = system.add_body(ground);
        let law = actuation(&of(&case, 3)[0]);
        let (id, motor) = w.install(&mut system, ground, law).unwrap();
        for r in of(&case, 5) {
            assert!(motor.command(&mut system));
            system.step(0.01).unwrap();
            let b = system.body(id).unwrap();
            let (q, x, v, o) = (b.orientation, b.position, b.velocity, b.angular_velocity);
            let what = format!("step {}", r[0]);
            for (a, e) in [x.x, x.y, x.z, q.w, q.x, q.y, q.z].iter().zip(&r[1..]) {
                position.close(*a, *e, &what);
            }
            for (a, e) in [v.x, v.y, v.z, o.x, o.y, o.z].iter().zip(&r[8..]) {
                velocity.close(*a, *e, &what);
            }
        }
    }
    println!(
        "largest error {:e} in position, {:e} in velocity",
        position.largest(),
        velocity.largest()
    );
}

#[test]
fn periodic_sides_repeat_the_particle_spacing() {
    // Default: the period in Y is the number of rows times the spacing, so the first row is one
    // spacing beyond the last. Compiled (ChFsiProblemSPH.cpp:1253): two rows less.
    let mut p = Problem::new(Grid::Cartesian, 0.1, 2).unwrap();
    let tank = WaveTank {
        kind: WavemakerType::Piston,
        pos: Vec3::ZERO,
        size: Vec3::new(0.5, 0.4, 0.3),
        depth: 0.2,
        periodic: true,
        end_wall: true,
        profile: None,
    };
    let rest: Rc<dyn ScalarFunction> = Rc::new(|_: f64| 0.);
    p.construct_wave_tank(&tank, rest.clone()).unwrap();
    let m = p.initialize().unwrap();
    assert_eq!(m.bc, [BcType::None, BcType::Periodic, BcType::None]);
    let period = m.domain.max.y - m.domain.min.y;
    let rows = (m.sph_aabb.max.y - m.sph_aabb.min.y) / 0.1 + 1.;
    assert!((rows - 5.).abs() < 1e-12 && (period - rows * 0.1).abs() < 1e-12);
    assert!((m.domain.min.y - (m.sph_aabb.min.y - 0.05)).abs() < 1e-12);
    let mut q = Problem::new(Grid::Cartesian, 0.1, 2).unwrap();
    q.set_compiled_quirks(true);
    q.construct_wave_tank(&tank, rest).unwrap();
    let d = q.initialize().unwrap().domain;
    assert!((d.max.y - d.min.y - 0.3).abs() < 1e-12);
}

#[test]
fn relocated_markers_lose_their_state() {
    // BCEShift, SPHMoveAABB2AABB and WriteReconstructedSurface on the marker state of a tank after
    // one step. The functors are compared with the compiled ones through CRMTerrain::Synchronize in
    // crm_terrain.rs; here each runs alone.
    let mut p = Problem::new(Grid::Cartesian, 0.1, 2).unwrap();
    p.construct_box(Vec3::new(0.4, 0.4, 0.4), Vec3::ZERO, 0x2F)
        .unwrap();
    let (mut s, _) = Fluid::from_problem(&mut p, config(0.1), &properties(), &[]).unwrap();
    s.step(1e-4).unwrap();
    let before = s.clone();
    let nan = Vec3::new(f64::NAN, 0., 0.);
    let huge = Vec3::new(f64::MAX, 0., 0.);
    assert!(!s.shift_walls(nan, false) && s.shift_walls(huge, false));
    s = before.clone();
    assert!(s.shift_walls(Vec3::new(0.1, 0., -0.2), false));
    let (nf, a, b) = (s.num_fluid(), before.state(), s.state());
    for i in 0..b.position.len() {
        if i < nf {
            assert_eq!(b.position[i], a.position[i]);
            assert_eq!(b.rho_pres_mu[i], a.rho_pres_mu[i]);
        } else {
            assert_eq!(b.position[i], a.position[i] + Vec3::new(0.1, 0., -0.2));
            assert_eq!(b.rho_pres_mu[i], [1000., 0., 1e-3, 0.]);
        }
    }
    // SPHShift takes the particles and leaves the walls.
    let mut s = before.clone();
    assert!(!s.shift_particles(nan, false) && s.state() == before.state());
    assert!(s.shift_particles(Vec3::new(0.1, 0., -0.2), false));
    let b = s.state();
    for i in 0..nf {
        assert_eq!(b.position[i], a.position[i] + Vec3::new(0.1, 0., -0.2));
        assert_eq!(b.velocity[i], Vec3::ZERO);
        assert_eq!(b.rho_pres_mu[i], [1000., 0., 1e-3, -1.]);
    }
    assert_eq!(b.position[nf..], a.position[nf..]);
    assert_eq!(b.rho_pres_mu[nf..], a.rho_pres_mu[nf..]);
    // The lowest layer (25 particles) moves to the grid points 6..=10, 0..=4 of layer 7.
    let mut s = before.clone();
    let (low, high) = (Vec3::new(-1., -1., -0.05), Vec3::new(1., 1., 0.05));
    let dest = IntAabb {
        min: [6, 0, 7],
        max: [10, 4, 7],
    };
    assert_eq!(s.move_particles(low, nan, dest, 0.1, false), None);
    assert_eq!(s.move_particles(low, high, dest, f64::NAN, false), None);
    assert_eq!(s.state(), before.state());
    assert_eq!(s.move_particles(low, high, dest, 0.1, false), Some(25));
    let b = s.state();
    for k in 0..25 {
        let at = Vec3::new((6 + k % 5) as f64, (k / 5) as f64, 7.) * 0.1;
        assert!((b.position[k] - at).norm() < 1e-12, "{k}");
        assert_eq!(b.velocity[k], Vec3::ZERO);
        assert_eq!(b.rho_pres_mu[k], [1000., 0., 1e-3, -1.]);
    }
    assert!(b.position[25..nf].iter().all(|p| p.z > 0.05));
    assert_eq!(b.position[nf..], a.position[nf..]);
    // MarkerType::BCE_WALL: the same functors on the walls alone, against the relocator.
    let mut s = before.clone();
    let (low, high) = (Vec3::new(-1., -1., -1.), Vec3::new(1., 1., 0.05));
    assert_eq!(s.move_walls(low, nan, dest, 0.1, false), None);
    assert_eq!(s.state(), before.state());
    let walls = nf..nf + before.counts().walls;
    let mut markers: Vec<Marker> = (walls.clone())
        .map(|i| Marker {
            position: a.position[i],
            velocity: a.velocity[i],
            rho_pres_mu: a.rho_pres_mu[i],
        })
        .collect();
    let mut tau = vec![[Vec3::ZERO; 2]; markers.len()];
    let props = DefaultProperties {
        rho0: 1000.,
        mu0: 1e-3,
    };
    let moved = move_aabb_to_aabb(&mut markers, &mut tau, low, high, dest, 0.1, props).unwrap();
    assert!(moved > 25 && moved < markers.len());
    assert_eq!(s.move_walls(low, high, dest, 0.1, false), Some(moved));
    let b = s.state();
    for (i, m) in walls.clone().zip(&markers) {
        assert_eq!(
            (b.position[i], b.rho_pres_mu[i]),
            (m.position, m.rho_pres_mu)
        );
        assert_eq!(b.velocity[i], m.velocity);
    }
    assert_eq!(b.position[..nf], a.position[..nf]);
    assert_eq!(b.position[walls.end..], a.position[walls.end..]);

    // The particle radius is half the spacing; the settings are those of SetSplashsurfParameters.
    let settings = Splashsurf {
        smoothing_length: 2.,
        cube_size: 0.75,
        surface_threshold: 0.5,
        ..Default::default()
    };
    let (file, command) = before
        .reconstructed_surface(&settings, "splashsurf", "out", "surf", true)
        .unwrap();
    assert_eq!(file.0, "out/surf.json");
    let fluid = &before.state().position[..nf];
    assert_eq!(Some(file.1), particle_file_json(fluid));
    assert_eq!(
        command,
        "splashsurf reconstruct out/surf.json  -r 0.050000 -l 2.000000 -c 0.750000 -t 0.500000 -q  --subdomain-grid=on    -o out/surf.obj &"
    );
    let bad = Splashsurf {
        cube_size: f64::NAN,
        ..settings
    };
    assert_eq!(
        before.reconstructed_surface(&bad, "splashsurf", "out", "surf", true),
        None
    );
}

/// A closed cube of half size `a` around the origin, with outward faces.
fn cube(a: f64) -> (Vec<Vec3>, Vec<[usize; 3]>) {
    let corner = |i: i32, bit: i32| if i & bit == 0 { -a } else { a };
    let vertices = (0..8)
        .map(|i| Vec3::new(corner(i, 1), corner(i, 2), corner(i, 4)))
        .collect();
    let faces = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    (vertices, faces)
}

#[test]
fn solids_take_the_reference_frame_of_the_body() {
    // A sphere at the reference point of a body whose center of mass lies 0.3 m beside it: the
    // particles within the radius plus one spacing of the reference point go, and with the compiled
    // quirks those around the center of mass.
    let holes = |quirks: bool, mesh: bool| {
        let mut p = Problem::new(Grid::Cartesian, 0.05, 2).unwrap();
        p.set_compiled_quirks(quirks);
        p.construct_box(Vec3::new(1., 0.6, 0.6), Vec3::new(0., 0., -0.3), 0)
            .unwrap();
        let mut body = Body::new(1., Vec3::new(0.3, 0., 0.)).unwrap();
        body.reference_to_com = Frame::new(Vec3::new(-0.3, 0., 0.), Quat::IDENTITY);
        let mut system = System::new(GRAVITY);
        let id = system.add_body(body);
        let mut shapes = vec![Shape::Sphere {
            center: Vec3::ZERO,
            radius: 0.11,
        }];
        if mesh {
            shapes.clear();
            let (v, f) = cube(0.12);
            p.add_body_mesh(
                0,
                BodyMesh::new(&v, &f, Vec3::ZERO, 1., Frame::IDENTITY).unwrap(),
            );
        }
        let bodies = [RigidBody {
            id,
            shapes,
            check_embedded: true,
        }];
        let all: Vec<Vec3> = p.initialize().unwrap().sph;
        let list = p.place_bodies(&system, &bodies).unwrap();
        let left = p.prepare(&list).unwrap();
        let gone: Vec<Vec3> = all
            .into_iter()
            .filter(|x| !left.markers.sph.contains(x))
            .collect();
        assert_eq!(gone.len(), left.removed[0]);
        assert!(!gone.is_empty());
        gone.iter().fold(Vec3::ZERO, |a, &x| a + x) / gone.len() as f64
    };
    // The search box of a sphere is centered on its markers at the reference point in both modes, so
    // the compiled code finds no particle of the sphere there; the mesh shows the shift.
    assert!(holes(false, false).norm() < 1e-9);
    // The 5 markers per axis of the cube start at its corner -0.12 m: centered at 0.08 - 0.1.
    assert!((holes(false, true).x).abs() < 0.03);
    assert!((holes(true, true).x - 0.3).abs() < 0.03);
}

#[test]
fn descriptions_build_the_wave_tank() {
    let mut d = SphDescription::default();
    d.sph.initial_spacing = 0.1;
    let tank = TankDescription {
        kind: WavemakerType::Flap,
        dimensions: Vec3::new(1., 0.3, 0.5),
        origin: Vec3::new(0.2, 0., 0.),
        depth: 0.3,
        end_wall: false,
        profile: Some(vec![[0., 0.], [0.5, 0.], [1., 0.4]]),
        actuation: FunctionSpec::Ramp {
            intercept: 0.,
            slope: 0.2,
        },
        actuation_delay: 5e-4,
    };
    d.wave_tank = Some(tank);
    let (mut p, props) = Problem::from_description(&d).unwrap();
    let layers = d.sph.num_bce_layers as usize;
    let mut q = Problem::new(Grid::Cartesian, 0.1, layers).unwrap();
    let bottom = |x: f64| ((x - 0.5) * 0.8).max(0.);
    let tank = WaveTank {
        kind: WavemakerType::Flap,
        pos: Vec3::new(0.2, 0., 0.),
        size: Vec3::new(1., 0.3, 0.5),
        depth: 0.3,
        periodic: false,
        end_wall: false,
        profile: Some(&bottom),
    };
    q.construct_wave_tank(&tank, Rc::new(|_: f64| 0.)).unwrap();
    assert_eq!(p.initialize(), q.initialize());
    assert_eq!(p.wavemaker(), q.wavemaker());
    // At rest before the delay, then the ramp.
    let mut system = System::new(props.gravity);
    let config = Config::from_description(&d, &props).unwrap();
    let mut s = p
        .build_fsi(&mut system, &[], &props, config, 2.5e-4)
        .unwrap();
    let id = s.wavemaker.unwrap();
    let mut angles = Vec::new();
    for _ in 0..4 {
        s.fsi.step(&mut system, 2.5e-4).unwrap();
        angles.push(2. * system.body(id).unwrap().orientation.y.asin());
    }
    assert!(angles[0].abs() < 1e-10, "{angles:?}");
    let last = 0.2 * (system.time() - 5e-4);
    assert!((angles[3] - last).abs() < 1e-10, "{angles:?} {last}");
}

#[test]
fn rejected_solids_leave_the_problem_unchanged() {
    let mut p = Problem::new(Grid::Cartesian, 0.1, 2).unwrap();
    p.construct_box(Vec3::new(1., 1., 1.), Vec3::ZERO, 0)
        .unwrap();
    let before = p.clone();
    let rest: Rc<dyn ScalarFunction> = Rc::new(|_: f64| 0.);
    let good = WaveTank {
        kind: WavemakerType::Piston,
        pos: Vec3::ZERO,
        size: Vec3::new(1., 0.3, 0.5),
        depth: 0.3,
        periodic: false,
        end_wall: true,
        profile: None,
    };
    let (below, huge) = (|_: f64| -0.1, |_: f64| 1e300);
    let bad = [
        WaveTank {
            pos: Vec3::new(f64::NAN, 0., 0.),
            ..good
        },
        WaveTank {
            size: Vec3::new(-1., 1., 1.),
            ..good
        },
        WaveTank { depth: -1., ..good },
        WaveTank {
            depth: f64::INFINITY,
            ..good
        },
        WaveTank {
            profile: Some(&below),
            ..good
        },
    ];
    for tank in &bad {
        assert_eq!(
            p.construct_wave_tank(tank, rest.clone()),
            Err(Error::InvalidInput)
        );
    }
    let large = [
        WaveTank {
            size: Vec3::new(1e5, 1e5, 1e5),
            ..good
        },
        WaveTank {
            profile: Some(&huge),
            ..good
        },
    ];
    for tank in &large {
        assert_eq!(
            p.construct_wave_tank(tank, rest.clone()),
            Err(Error::TooLarge)
        );
    }
    assert_eq!(
        p.construct_wave_tank(&good, Rc::new(|_: f64| f64::NAN)),
        Err(Error::InvalidInput)
    );
    let mut ring = Problem::new(Grid::Cylindrical, 0.1, 2).unwrap();
    assert_eq!(ring.construct_wave_tank(&good, rest), Err(Error::WrongGrid));
    assert_eq!(
        ring.construct_points(("", ""), ("", ""), Vec3::ZERO, true),
        Err(Error::WrongGrid)
    );
    // A position outside the grid, and more points than a problem holds.
    let far = ("", "1e300 0 0");
    assert_eq!(
        p.construct_points(far, ("", ""), Vec3::ZERO, false),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        p.construct_points(("", ""), ("", ""), Vec3::new(f64::NAN, 0., 0.), true),
        Err(Error::InvalidInput)
    );
    // A mesh: a face index out of range, an interior point outside, a missing body.
    let (v, f) = cube(0.2);
    assert!(BodyMesh::new(&v[..7], &f, Vec3::ZERO, 1., Frame::IDENTITY).is_none());
    assert!(BodyMesh::new(&v, &f, Vec3::ZERO, f64::NAN, Frame::IDENTITY).is_none());
    let outside = BodyMesh::new(&v, &f, Vec3::new(3., 0., 0.), 1., Frame::IDENTITY).unwrap();
    let at = Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY);
    assert_eq!(
        p.remove_inside_mesh(at, &outside),
        Err(Error::NotWatertight)
    );
    // An open mesh has no interior grid point between its two parities, so the fill escapes.
    let open = BodyMesh::new(&v, &f[..6], Vec3::ZERO, 1., Frame::IDENTITY).unwrap();
    assert_eq!(p.remove_inside_mesh(at, &open), Err(Error::NotWatertight));
    assert!(!p.name_body(0, &"x".repeat(257)) && !p.name_body(MAX_POINTS, "x"));
    assert_eq!(p, before);
    p.add_body_mesh(0, outside);
    let before = p.clone();
    assert_eq!(p.prepare(&[]).err(), Some(Error::InvalidInput));
    assert_eq!(p, before);
}

/// WaveTankRampBeach and WaveTankParabolicBeach.
#[test]
fn predefined_beaches_match_their_classes() {
    let mut samples = 0;
    for (kind, case) in cases().values().take(2).enumerate() {
        for r in of(case, 24) {
            let beach = match kind {
                0 => Beach::Ramp {
                    start: r[0],
                    slope: r[1],
                },
                _ => Beach::Parabolic {
                    start: r[0],
                    coefficient: r[1],
                },
            };
            CHECK.close(beach.height(r[2]), r[3], "beach");
            samples += 1;
        }
    }
    assert_eq!(samples, 108);
}

#[test]
fn grid_bce_is_selected_by_registration_order() {
    let mut p = Problem::new(Grid::Cartesian, 0.25, 2).unwrap();
    p.construct_box(Vec3::new(1., 1., 1.), Vec3::ZERO, 0)
        .unwrap();
    let center = Vec3::new(0.5, 0.125, -0.25);
    let rot = Quat::from_axis_angle(Vec3::Y, 0.37);
    let reference = Frame::new(
        Vec3::new(0.1, -0.2, 0.3),
        Quat::from_axis_angle(Vec3::X, 0.19),
    )
    .inverse();
    let mut sys = System::new(GRAVITY);
    // Body IDs deliberately differ from the order of FSI registration.
    sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mut bodies = Vec::new();
    for i in 0..4 {
        let mut b = Body::new(1., Vec3::new(4. * i as f64, 0., 3.)).unwrap();
        b.orientation = Quat::from_axis_angle(Vec3::Z, -0.41);
        b.reference_to_com = reference;
        let shape = if i < 2 {
            Shape::Sphere {
                center,
                radius: 0.75,
            }
        } else {
            Shape::Cylinder {
                center,
                rot,
                radius: 0.75,
                length: 1.5,
            }
        };
        bodies.push(RigidBody {
            id: sys.add_body(b),
            shapes: vec![shape],
            check_embedded: i % 2 == 0,
        });
    }
    p.set_body_grid_bce(1, true);
    p.set_body_grid_bce(2, true);
    p.set_body_grid_bce(3, true);
    p.set_body_grid_bce(3, false);
    let placed = p.place_bodies(&sys, &bodies).unwrap();
    p.set_body_grid_bce(4, true);
    let before = p.clone();
    assert_eq!(p.prepare(&placed).err(), Some(Error::InvalidInput));
    assert_eq!(p, before);
    p.set_body_grid_bce(4, false);
    // C++ marker counts from the sphere and cylinder in sph-grid-bce.hpp.
    let counts = [122, 150, 200, 234];
    let prepared = p.clone().prepare(&placed).unwrap();
    for (i, points) in prepared.bodies.iter().enumerate() {
        let polar = i == 0 || i == 3;
        let expected = if i < 2 {
            chrono_rs::bce::sphere(0.75, 0.25, 2, false, polar, false)
        } else {
            chrono_rs::bce::cylinder(0.75, 1.5, 0.25, 2, false, polar)
        }
        .unwrap();
        assert_eq!(points.len(), counts[i]);
        assert_eq!(points.len(), expected.len());
        for (&point, local) in points.iter().zip(expected) {
            let x = center + if i < 2 { local } else { rot.rotate(local) };
            assert!((point - reference.transform_point(x)).norm() < 1e-12);
        }
    }
    let setup = p
        .build_fsi(&mut sys, &bodies, &properties(), config(0.25), 1e-4)
        .unwrap();
    for (i, count) in counts.into_iter().enumerate() {
        assert_eq!(setup.fsi.fluid().num_body_markers(i), Some(count));
    }
}

// #776, utest_FSI-SPH_flex2D_pruning.cpp. The checked face points along +Z.
// Each pattern prunes the same number of particles but at different heights.
#[test]
fn shell_pruning_uses_each_surfaces_pattern() {
    use std::collections::BTreeSet;
    use ShellPattern::{Centered, Inward, Outward};
    let shell = |z, pattern, remove_center| FeaSurface::Shell {
        nodes: vec![
            Vec3::new(0., 0., z),
            Vec3::new(0.09, 0., z),
            Vec3::new(0., 0.09, z),
        ],
        triangles: vec![ShellTriangle {
            nodes: [0, 1, 2],
            owns_node: [true; 3],
            owns_edge: [true; 3],
        }],
        pattern,
        remove_center,
    };
    for (pattern, omit, other_omit, bottom, solid) in [
        (Centered, true, false, 3, 30),
        (Inward, false, true, 2, 30),
        (Outward, false, true, 4, 30),
        (Centered, true, true, 3, 24),
        (Centered, false, false, 3, 36),
    ] {
        let mut expected = BTreeSet::new();
        for x in -4..=4 {
            for y in -4..=4 {
                for z in 0..=8 {
                    if !(bottom..bottom + 3).contains(&z) || x < 0 || y < 0 || x + y > 2 {
                        expected.insert([x, y, z]);
                    }
                }
            }
        }
        for first in [true, false] {
            let mut p = Problem::new(Grid::Cartesian, 0.05, 3).unwrap();
            for checked in [first, !first] {
                let surface = if checked {
                    shell(0.2, pattern, omit)
                } else {
                    shell(0.35, Centered, other_omit)
                };
                p.add_fea_surface(surface, checked).unwrap();
            }
            p.construct_box(Vec3::new(0.4, 0.4, 0.4), Vec3::ZERO, 0)
                .unwrap();
            let props = ParticleProperties {
                viscosity: 1.,
                ..properties()
            };
            let (s, _) = Fluid::from_problem(&mut p, config(0.05), &props, &[]).unwrap();
            let state = s.state();
            assert_eq!(s.num_fluid(), 711);
            assert_eq!(
                state.rho_pres_mu.iter().filter(|r| r[3] == 3.).count(),
                solid
            );
            let cells: BTreeSet<_> = state
                .position
                .iter()
                .zip(&state.rho_pres_mu)
                .filter(|(_, r)| r[3] == -1.)
                .map(|(v, _)| [v.x, v.y, v.z].map(|x| (x / 0.05).round() as i32))
                .collect();
            assert_eq!(cells, expected);
        }
    }
}
