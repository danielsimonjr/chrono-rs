//! Replays `terrain-scm-report.csv` from the compiled SCMTerrain
//! (SCMTerrain.cpp, src/tests/rust/terrain-scm-report.sh) in a build without a
//! GPU: the back-ends and GPU settings, the text of PrintStepStatistics with
//! the compiled times, and the soil forces on the nodes of a deformable
//! surface. The times themselves are those of the machine that wrote the table.
use chrono_rs::{
    geometry::CollisionMesh,
    math::{Quat, Vec3},
    physics::{Body, System},
    scm::{ActiveDomain, Backend, Bulldozing, GpuSettings, Grid, Mesh, PhasedStep, StepTimers},
    soil::{Contact, Node, Soil, Stress},
    surface::TriangleMesh,
};
use std::sync::atomic::{AtomicU64, Ordering};

/// Force and torque of the box in N and N m; measured 3.4e-13.
const LOAD_TOL: f64 = 3e-12;
/// Node forces in N, whose rays C++ casts in single precision, as the grid
/// does for a surface; measured 1.1e-13.
const NODE_TOL: f64 = 1e-12;
const DELTA: f64 = 0.0625;
const DT: f64 = 0.01;

fn rows(kind: &str) -> Vec<Vec<f64>> {
    let table = include_str!("terrain-scm-report.csv").lines();
    let rows = table.filter_map(|l| l.strip_prefix(kind)?.strip_prefix(','));
    rows.map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The two texts of PrintStepStatistics: before the first step and after the
/// last one.
fn texts() -> [String; 2] {
    let table = include_str!("terrain-scm-report.csv").lines();
    let lines: Vec<&str> = table.filter_map(|l| l.strip_prefix("text,")).collect();
    let (before, after) = lines.split_at(lines.len() / 2);
    [before, after].map(|l| l.join("\n") + "\n")
}

fn soil() -> Soil {
    Soil {
        k_phi: 2e5,
        k_c: 0.,
        n: 1.1,
        cohesion: 0.,
        friction_deg: 30.,
        janosi: 0.01,
        elastic: 4e7,
        damping: 3e4,
    }
}

fn grid() -> Grid {
    Grid::new(Vec3::new(-1.25, -0.75, 0.), 41, 25, DELTA, soil()).unwrap()
}

fn surface(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
}

fn cuboid() -> Mesh {
    let s = |bit: usize, k: usize| if k & bit != 0 { 1. } else { -1. };
    let v = (0..8)
        .map(|k| Vec3::new(s(1, k) * 0.15, s(2, k) * 0.1, s(4, k) * 0.05))
        .collect();
    let f = vec![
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
    Mesh::new(v, f, 0.0078125).unwrap()
}

/// The box of the generator before its step `k`.
fn impose(body: &mut Body, k: usize) {
    let t = k as f64 * DT;
    body.orientation = Quat::from_axis_angle(Vec3::Z, 0.3 + 0.2 * t);
    body.position = Vec3::new(-0.3 + 0.4 * t, 0.1 - 0.1 * t, 0.05 - 0.0008 * k as f64);
    body.velocity = Vec3::new(0.4, -0.1, -0.08);
    body.angular_velocity = Vec3::new(0., 0., 0.2);
}

fn box_system() -> System {
    let mut grid = grid()
        .with_bulldozing(Bulldozing {
            erosion_angle_deg: 40.,
            flow_factor: 1.2,
            iterations: 0,
            propagations: 2,
        })
        .unwrap();
    assert!(grid.add_body(0, Some(cuboid()), None).is_some());
    assert!(grid.add_active_domain(ActiveDomain {
        body: 0,
        center: Vec3::ZERO,
        dimensions: Vec3::new(0.5, 0.4, 0.3),
    }));
    let mut sys = System::new(Vec3::ZERO);
    sys.add_body(Body::new(1000., Vec3::ZERO).unwrap());
    assert!(sys.set_scm(Some(grid)));
    sys
}

fn close(what: &str, actual: Vec3, expected: &[f64], tol: f64) -> f64 {
    let error = [actual.x, actual.y, actual.z]
        .iter()
        .zip(expected)
        .fold(0_f64, |m, (a, b)| m.max((a - b).abs()));
    assert!(
        error <= tol,
        "{what}: {actual:?} vs {expected:?}, {error:e}"
    );
    error
}

#[test]
fn back_ends_and_gpu_settings_match_the_compiled_defaults() {
    let mut grid = grid();
    let backends = rows("backend");
    let both = |g: &Grid| {
        let [ray, force] = [g.ray_cast_backend(), g.contact_force_backend()];
        vec![f64::from(ray as u32), f64::from(force as u32)]
    };
    assert_eq!(both(&grid), backends[0]);
    grid.set_ray_cast_backend(Backend::Cpu);
    grid.set_contact_force_backend(Backend::Auto);
    assert_eq!(both(&grid), backends[1]);
    grid.set_backend(Backend::Gpu);
    assert_eq!(both(&grid), backends[2]);
    let settings = |g: &Grid| {
        let s = g.gpu_settings();
        let flags = [s.asynchronous, s.profile, s.raycast_fp64].map(|v| f64::from(u8::from(v)));
        let mut row = vec![s.min_hits as f64, s.reserve_hits as f64];
        row.extend(flags);
        row
    };
    let expected = rows("gpu");
    assert_eq!(settings(&grid), expected[0]);
    grid.set_gpu_settings(GpuSettings {
        min_hits: 12,
        reserve_hits: 4096,
        asynchronous: false,
        profile: true,
        raycast_fp64: true,
    });
    assert_eq!(settings(&grid), expected[1]);
    assert_eq!(Backend::from_index(2), Some(Backend::Gpu));
    assert_eq!(Backend::from_index(3), None);
}

/// A step of a deformable plate with a law that stands in for a GPU and
/// marks its stresses: which back-end the step used.
#[test]
fn only_a_qualifying_step_calls_the_gpu_law() {
    let marked = |soil: &Soil, dt: f64, hits: &[(Node, Contact)]| {
        hits.iter()
            .map(|&(mut n, c)| {
                let s = n.step(soil, c, dt).ok()?;
                let pressure = 2. * s.pressure;
                Some((n, Stress { pressure, ..s }))
            })
            .collect::<Option<Vec<_>>>()
    };
    let plate = |z: f64| {
        let v = [(-0.2, -0.2), (0.2, -0.2), (0.2, 0.2), (-0.2, 0.2)];
        let v = v.map(|(x, y)| Vec3::new(x, y, z)).to_vec();
        surface(v, vec![[0, 1, 2], [0, 2, 3]])
    };
    let run = |backend: Backend, min_hits: usize, law: &mut chrono_rs::scm::SoilLaw| {
        let mut grid = grid();
        let k = grid.add_surface(plate(-0.02), 0., None).unwrap();
        grid.set_contact_force_backend(backend);
        grid.set_gpu_settings(GpuSettings {
            min_hits,
            ..Default::default()
        });
        let hits = grid.step_on(&mut [], DT, law).unwrap().hits;
        let force = grid.surface_force(k, 0).unwrap().z;
        (hits, force, grid.contact_force_gpu_steps())
    };
    let (hits, cpu, steps) = run(Backend::Cpu, 0, &mut { marked });
    assert_eq!((hits, steps), (49, 0));
    let gpu = (hits, 2. * cpu, 1);
    assert_eq!(run(Backend::Auto, hits, &mut { marked }), gpu);
    assert_eq!(
        run(Backend::Auto, hits + 1, &mut { marked }),
        (hits, cpu, 0)
    );
    assert_eq!(run(Backend::Gpu, hits + 1, &mut { marked }), gpu);
    // A law that cannot do the step leaves it to the CPU.
    let refused = run(Backend::Gpu, 0, &mut |_, _, _| None);
    assert_eq!(refused, (hits, cpu, 0));
}

#[test]
fn step_statistics_match_the_compiled_text() {
    let [before, after] = texts();
    let mut sys = box_system();
    assert_eq!(sys.scm().unwrap().step_statistics(), before);
    for k in 0..20 {
        impose(sys.body_mut(0).unwrap(), k);
        sys.step(DT).unwrap();
    }
    let load = sys.scm_load(0).unwrap();
    let force = &rows("force")[0];
    let a = close("force", load.force, &force[..3], LOAD_TOL);
    let b = close("torque", load.torque, &force[3..], LOAD_TOL);
    println!("load error {:e}", a.max(b));
    let available = &rows("available")[0];
    let grid = sys.scm().unwrap();
    let steps = [grid.ray_cast_gpu_steps(), grid.contact_force_gpu_steps()].map(|n| n as f64);
    assert_eq!(available, &[0., steps[0], steps[1]]);
    // The compiled times: the getters, and the text for the parts of
    // bulldozing, which have none.
    let printed = |label: &str| -> f64 {
        let line = after.lines().find(|l| l.contains(label)).unwrap();
        line.split_whitespace().last().unwrap().parse().unwrap()
    };
    let ms = &rows("timers")[0];
    let timers = StepTimers {
        active_domains: ms[0] * 1e-3,
        ray_testing: ms[1] * 1e-3,
        ray_casting: ms[2] * 1e-3,
        contact_patches: ms[3] * 1e-3,
        contact_forces: ms[4] * 1e-3,
        bulldozing: ms[5] * 1e-3,
        bulldozing_boundary: printed("Raise boundary:") * 1e-3,
        bulldozing_domain: printed("Compute domain:") * 1e-3,
        bulldozing_erosion: printed("Apply erosion:") * 1e-3,
        visualization: ms[6] * 1e-3,
    };
    let mut grid = sys.scm().unwrap().clone();
    assert!(grid.set_step_timers(timers));
    assert_eq!(grid.step_statistics(), after);
    for bad in [-1e-9, f64::NAN, f64::INFINITY] {
        assert!(!grid.set_step_timers(StepTimers {
            bulldozing_erosion: bad,
            ..timers
        }));
        assert_eq!(grid.step_timers(), timers);
    }
}

static TICKS: AtomicU64 = AtomicU64::new(0);

/// A clock that moves one microsecond at each reading, so that a phase
/// between two readings lasts one microsecond.
fn tick() -> u64 {
    1000 * TICKS.fetch_add(1, Ordering::Relaxed)
}

#[test]
fn step_timers_add_the_phases_of_the_step() {
    let us = |n: f64| n * 1e-6;
    let mut sys = box_system();
    impose(sys.body_mut(0).unwrap(), 19);
    // The same work phase by phase leaves the system alone.
    let mut phased = PhasedStep::new(&sys, DT).unwrap();
    assert_eq!(
        (0..20).filter(|_| phased.advance()).count(),
        PhasedStep::PHASES
    );
    assert_eq!(sys.scm().unwrap().deformed_node_count(), 0);
    let mut grid = sys.scm().unwrap().clone();
    grid.set_clock(Some(tick));
    assert!(sys.set_scm(Some(grid)));
    sys.step(DT).unwrap();
    let timers = sys.scm().unwrap().step_timers();
    let expected = PhasedStep::timers([us(1.); PhasedStep::PHASES]);
    let pairs = [
        (timers.active_domains, expected.active_domains, 1.),
        (timers.ray_testing, expected.ray_testing, 1.),
        (timers.ray_casting, expected.ray_casting, 2.),
        (timers.contact_patches, expected.contact_patches, 1.),
        (timers.contact_forces, expected.contact_forces, 1.),
        (timers.bulldozing, expected.bulldozing, 3.),
        (timers.bulldozing_boundary, expected.bulldozing_boundary, 1.),
        (timers.bulldozing_domain, expected.bulldozing_domain, 1.),
        (timers.bulldozing_erosion, expected.bulldozing_erosion, 1.),
        (timers.visualization, expected.visualization, 1.),
    ];
    for (i, (a, b, n)) in pairs.into_iter().enumerate() {
        assert!(
            (a - us(n)).abs() < 1e-18 && (b - us(n)).abs() < 1e-18,
            "{i}: {a} {b}"
        );
    }
    assert!(PhasedStep::new(&sys, 0.).is_none());
    assert!(PhasedStep::new(&sys, f64::NAN).is_none());
    assert!(PhasedStep::new(&System::new(Vec3::ZERO), DT).is_none());
}

#[test]
fn node_forces_match_the_compiled_surface() {
    let faces: Vec<[usize; 3]> = [0, 1, 3, 4]
        .iter()
        .flat_map(|&c| [[c, c + 1, c + 4], [c, c + 4, c + 3]])
        .collect();
    let plate = |k: usize| {
        let step = k as f64;
        let nodes = (0..9).map(|i| {
            let (a, b) = ((i % 3) as f64, (i / 3) as f64);
            let z = if i % 3 == 2 {
                0.05
            } else {
                -0.003 * step - 0.002 * b
            };
            Vec3::new(
                -0.3 + 0.3 * a + 0.004 * step,
                -0.2 + 0.2 * b + 0.001 * step,
                z,
            )
        });
        surface(nodes.collect(), faces.clone())
    };
    let velocities: Vec<Vec3> = (0..9)
        .map(|i| {
            Vec3::new(
                0.4,
                0.1 + 0.05 * i as f64,
                if i % 3 == 2 { 0. } else { -0.3 },
            )
        })
        .collect();
    let mut grid = grid();
    let id = grid.add_surface(plate(0), 0.005, None).unwrap();
    let mut sys = System::new(Vec3::ZERO);
    assert!(sys.set_scm(Some(grid)));
    let rows = rows("nodes");
    let (mut worst, mut loaded) = (0_f64, 0);
    for (k, step) in rows.chunks(9).enumerate() {
        let mut grid = sys.scm().unwrap().clone();
        assert!(grid.move_surface(id, plate(k), &velocities));
        assert!(sys.set_scm(Some(grid)));
        sys.step(DT).unwrap();
        for (i, row) in step.iter().enumerate() {
            assert_eq!(row[..2], [k as f64, i as f64]);
            let force = sys.scm().unwrap().surface_force(id, i);
            assert_eq!(f64::from(u8::from(force.is_some())), row[2], "{k} {i}");
            let what = format!("step {k}, node {i}");
            worst = worst.max(close(
                &what,
                force.unwrap_or(Vec3::ZERO),
                &row[3..],
                NODE_TOL,
            ));
            loaded += usize::from(force.is_some());
        }
    }
    assert_eq!(rows.len(), 54);
    assert!(loaded > 40 && loaded < 54, "{loaded}");
    println!("node force error {worst:e}");
}
