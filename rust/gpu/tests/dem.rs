//! The granular solver on a GPU against the CPU solver. The tolerance of each
//! scene is in `common/scenes.rs`.
mod common;
#[path = "common/scenes.rs"]
mod scenes;
use chrono_gpu::{dem::Dem, Error, Gpu};
use chrono_rs::{
    dem::{Cone, Friction, Integrator, Plane, Sphere},
    math::{Frame, Quat, Vec3},
};
use scenes::{v, Scene, DT, GAP, RADIUS};

// Both solvers have the same accessors. Return the motion, then the loads.
macro_rules! state {
    ($dem:expr) => {{
        let d = $dem;
        let mut motion = Vec::new();
        for (i, p) in d.particles().iter().enumerate() {
            motion.extend([p.position, p.velocity, d.angular_velocity(i).unwrap()]);
        }
        motion.extend(d.planes().iter().map(|p| p.position));
        motion.extend(d.cylinders().iter().map(|c| c.center));
        motion.extend(
            d.cones()
                .iter()
                .flat_map(|c| [c.tip, v(c.hmin, c.hmax, 0.)]),
        );
        for s in d.spheres() {
            motion.extend([s.center, s.velocity, s.angular_velocity]);
        }
        let loads = [
            &d.wall_forces()[..],
            d.plane_forces(),
            d.cylinder_forces(),
            d.cone_forces(),
            d.sphere_forces(),
            d.sphere_torques(),
            d.mesh_forces(),
            d.mesh_torques(),
        ]
        .concat();
        [motion, loads]
    }};
}

fn largest(a: &[Vec3], b: &[Vec3]) -> f64 {
    assert_eq!(a.len(), b.len());
    assert!(a.iter().chain(b).all(|v| v.is_finite()));
    a.iter()
        .zip(b)
        .flat_map(|(a, b)| [a.x - b.x, a.y - b.y, a.z - b.z])
        .fold(0., |m, x| x.abs().max(m))
}

fn compare(gpu: &Gpu, scene: Scene, warmup: usize) {
    let Scene {
        name, mut cpu, dt, ..
    } = scene;
    for _ in 0..warmup {
        cpu.step(dt).unwrap();
    }
    let mut grouped = Dem::new(gpu, cpu.clone()).unwrap();
    let mut single = Dem::new(gpu, cpu.clone()).unwrap();
    let mut peaks = [0f64; 2];
    for &steps in scene.batches {
        grouped.run(dt, steps).unwrap();
        for _ in 0..steps {
            cpu.step(dt).unwrap();
            single.step(dt).unwrap();
        }
        assert!((grouped.time() - cpu.time()).abs() < 1e-14);
        let (actual, expected) = (state!(grouped.state().unwrap()), state!(&cpu));
        assert_eq!(
            actual,
            state!(single.state().unwrap()),
            "{name}: grouping of steps"
        );
        for (k, limit) in [scene.state, scene.load].into_iter().enumerate() {
            let error = largest(&actual[k], &expected[k]);
            assert!(error <= limit, "{name}, warmup {warmup}: {error:e}");
            peaks[k] = peaks[k].max(error);
        }
        // A free grain overflows in the second step of this run. The next run
        // must continue from the committed state, history and accelerations.
        let time = grouped.time();
        assert_eq!(grouped.run(1e12, 2), Err(Error::NonFinite), "{name}");
        assert_eq!(
            (grouped.time(), state!(grouped.state().unwrap())),
            (time, actual),
            "{name}"
        );
    }
    println!(
        "{name}, warmup {warmup}: motion {:.1e}, loads {:.1e}",
        peaks[0], peaks[1]
    );
}

#[test]
fn scenes_match_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    for scene in scenes::all() {
        compare(&gpu, scene, 0);
    }
}

// dem-browser.cjs recorded the f64 Wasm solver and the f32 WebGPU solver of
// the browser modules, which use the same WGSL: one row of each per scene.
fn recorded_rows() -> Vec<(&'static str, Vec<Vec3>)> {
    include_str!("dem-browser.csv")
        .lines()
        .map(|line| {
            let mut fields = line.splitn(3, ',');
            let [name, _, values] = std::array::from_fn(|_| fields.next().unwrap());
            let values: Vec<f64> = values.split(',').map(|v| v.parse().unwrap()).collect();
            let vectors = values
                .as_chunks::<3>()
                .0
                .iter()
                .map(|&[x, y, z]| v(x, y, z));
            (name, vectors.collect())
        })
        .collect()
}

fn recorded_scenes() -> [Scene; 4] {
    [
        scenes::bed(),
        scenes::sphere(),
        scenes::mixed(false),
        scenes::mixed(true),
    ]
}

// Equal f64 results show that the CPU solver and the recorded Wasm rows
// describe the same scene. This needs no device.
#[test]
fn cpu_results_match_the_recorded_wasm_rows() {
    let rows = recorded_rows();
    let recorded = recorded_scenes();
    assert_eq!(rows.len(), 2 * recorded.len());
    for (mut scene, [wasm, _]) in recorded.into_iter().zip(rows.as_chunks().0) {
        let name = scene.name;
        assert_eq!(wasm.0, name);
        for &steps in scene.batches {
            for _ in 0..steps {
                scene.cpu.step(scene.dt).unwrap();
            }
        }
        let cpu = state!(&scene.cpu);
        let error = largest(&cpu.concat(), &wasm.1);
        println!("{name}: {error:.1e} from the recorded Wasm row");
        assert!(error < 1e-11, "{name}: {error:e}");
    }
}

#[test]
fn native_results_match_the_browser() {
    let Some(gpu) = common::gpu() else { return };
    let rows = recorded_rows();
    let recorded = recorded_scenes();
    assert_eq!(rows.len(), 2 * recorded.len());
    for (scene, [wasm, browser]) in recorded.into_iter().zip(rows.as_chunks().0) {
        let name = scene.name;
        assert_eq!([wasm.0, browser.0], [name; 2]);
        let mut native = Dem::new(&gpu, scene.cpu.clone()).unwrap();
        for &steps in scene.batches {
            native.run(scene.dt, steps).unwrap();
        }
        // Two f32 devices can differ from each other by twice the tolerance.
        let [motion, loads] = state!(native.state().unwrap());
        let (browser_motion, browser_loads) = browser.1.split_at(motion.len());
        let state = largest(&motion, browser_motion);
        let load = largest(&loads, browser_loads);
        println!("{name}: motion {state:.1e}, loads {load:.1e} from the browser");
        assert!(
            state <= 2. * scene.state && load <= 2. * scene.load,
            "{name}"
        );
    }
}

#[test]
fn a_running_cpu_solver_continues_on_the_gpu() {
    let Some(gpu) = common::gpu() else { return };
    for scene in scenes::all() {
        compare(&gpu, scene, 1);
    }
}

#[test]
fn long_runs_split_into_several_submissions() {
    let Some(gpu) = common::gpu() else { return };
    let mut cpu = scenes::sphere().cpu;
    for i in 0..240u32 {
        let (x, y) = (f64::from(i % 16) - 7.5, f64::from(i / 16) - 7.);
        cpu = scenes::grain(cpu, v(x / 4., y / 4., 0.5), Vec3::ZERO, Vec3::ZERO, true);
    }
    // 370 grains reach the limit of one submission after 980 steps.
    let mut long = Dem::new(&gpu, cpu.clone()).unwrap();
    let mut short = Dem::new(&gpu, cpu.clone()).unwrap();
    long.run(1e-4, 1000).unwrap();
    for _ in 0..4 {
        short.run(1e-4, 250).unwrap();
    }
    assert_eq!(
        state!(long.state().unwrap()),
        state!(short.state().unwrap())
    );
    assert!(long.state().unwrap().spheres()[0].center.z < 0.98);
}

#[test]
fn integrators_match_the_closed_form() {
    let Some(gpu) = common::gpu() else { return };
    // The first contact gives accelerations of (-4, 0, 64) m/s² and
    // (0, 60, 0) rad/s². The grain leaves the floor within one step.
    for (integrator, beta, gamma) in [
        (Integrator::CenteredDifference, 1., 1.),
        (Integrator::ForwardEuler, 0., 1.),
        (Integrator::ExtendedTaylor, 0.5, 1.),
        (Integrator::Chung, 28. / 27., 1.5),
    ] {
        let mut d = Dem::new(&gpu, scenes::impact(integrator)).unwrap();
        d.step(DT).unwrap();
        let velocity = v(1. - 4. * gamma * DT, 0., 5. + 64. * gamma * DT);
        let position = v(0., 0., GAP) + DT * v(1., 0., 5.) + beta * DT * DT * v(-4., 0., 64.);
        let s = d.state().unwrap();
        let p = s.particles()[0];
        assert!((p.velocity - velocity).norm() < 1e-6, "{integrator:?}");
        assert!((p.position - position).norm() < 1e-7, "{integrator:?}");
        assert!((s.angular_velocity(0).unwrap() - 60. * gamma * DT * Vec3::Y).norm() < 1e-6);
        assert!((s.wall_forces()[4] - v(2., 0., -32.)).norm() < 1e-5);
        d.step(DT).unwrap();
        assert_eq!(d.state().unwrap().wall_forces(), &[Vec3::ZERO; 6]);
    }
}

#[test]
fn boundary_rounding_does_not_create_forces() {
    let Some(gpu) = common::gpu() else { return };
    let (min, max) = (v(-8., -8., -8.), v(8., 8., 8.));
    let solver = |damping: f64, position: Vec3| {
        let gravity = -10. * Vec3::Z;
        let d = chrono_rs::dem::Dem::new(1., 0.5, 2000., damping, gravity, min, max).unwrap();
        scenes::grain(d, position, Vec3::ZERO, Vec3::ZERO, true)
    };
    // The plane starts at a coordinate that rounds to the f32 value 1. One
    // f64 increment crosses the midpoint to the next f32 value, so the
    // contact and its adhesion start in the second step.
    let mut cpu = solver(7., 2. * Vec3::X);
    assert!(cpu.set_attraction(0., 1.));
    cpu.add_plane(Plane {
        position: (1. + 4e-8) * Vec3::X,
        normal: Vec3::X,
        velocity: 4e-6 * Vec3::X,
        spin: 0.,
    })
    .unwrap();
    let mut d = Dem::new(&gpu, cpu.clone()).unwrap();
    d.step(0.01).unwrap();
    assert_eq!(d.state().unwrap().plane_forces(), [Vec3::ZERO]);
    d.step(0.01).unwrap();
    assert!((d.state().unwrap().plane_forces()[0] - 5. * Vec3::X).norm() < 1e-5);

    // Large damping would amplify a normal component of the surface speed.
    let mut cpu = solver(10000., v(1., 4., -2.));
    for spin in [0., 1000.] {
        cpu.add_plane(Plane {
            position: Vec3::ZERO,
            normal: v(1., 2., 3.),
            velocity: Vec3::ZERO,
            spin,
        })
        .unwrap();
    }
    let mut d = Dem::new(&gpu, cpu.clone()).unwrap();
    d.step(0.01).unwrap();
    let load = 2000. * (1. - 3. / 14f64.sqrt()).powf(1.5);
    let expected = -load * v(1., 2., 3.).normalized();
    assert!((d.state().unwrap().plane_forces()[0] - expected).norm() < 1e-3);
    let forces = d.state().unwrap().plane_forces();
    assert_eq!(forces[0], forces[1]);

    // This grain center is on both cones. Rounding of the normal must not
    // move it to the other side.
    let mut cpu = scenes::solver(2048., 0., Vec3::ZERO);
    cpu = scenes::grain(cpu, v(0.5, 0., 1.5), Vec3::ZERO, Vec3::ZERO, true);
    for slope in [3., -3.] {
        cpu.add_cone(Cone {
            tip: v(0., 0., 1.5 - slope / 2.),
            slope,
            hmin: 0.,
            hmax: 3.,
            outward: false,
            velocity: Vec3::ZERO,
        })
        .unwrap();
    }
    let mut d = Dem::new(&gpu, cpu.clone()).unwrap();
    d.step(DT).unwrap();
    let load = 2048. * RADIUS / 10f64.sqrt();
    for (force, x) in d.state().unwrap().cone_forces().iter().zip([3., -3.]) {
        assert!(
            (*force - load * v(x, 0., -1.)).norm() < 1e-4,
            "{force:?} {:?}",
            load * v(x, 0., -1.)
        );
    }
}

#[test]
fn mesh_faces_edges_and_motion() {
    let Some(gpu) = common::gpu() else { return };
    // Both sides of a face, a vertex and an exact touch, then the outside of
    // the edges and corners. These reach every region of both triangles.
    let mut offsets = vec![
        v(0.25, 0.125, GAP),
        v(0.25, 0.125, -GAP),
        Vec3::ZERO,
        v(0.25, 0.125, -RADIUS),
    ];
    let (low, middle, high) = (-3. / 64., 0.25, 0.5 + 3. / 64.);
    for x in [low, middle, high] {
        for y in [low, middle, high] {
            offsets.push(v(x, y, 4. / 64.));
        }
    }
    for offset in offsets {
        let mut cpu = scenes::solver(2048., 0., Vec3::ZERO);
        cpu = scenes::grain(cpu, Vec3::Z + offset, Vec3::ZERO, Vec3::ZERO, true);
        cpu.add_mesh(scenes::plate(Vec3::ZERO)).unwrap();
        let mut d = Dem::new(&gpu, cpu.clone()).unwrap();
        cpu.step(DT).unwrap();
        d.step(DT).unwrap();
        let [_, expected] = state!(&cpu);
        let [_, actual] = state!(d.state().unwrap());
        assert!(largest(&actual, &expected) < 2e-4, "{offset:?}");
    }

    for sliding in [false, true] {
        // A cyclic rotation turns the plate, given by a scaled quaternion.
        let mut cpu = scenes::solver(2048., 8., -8. * Vec3::Z);
        assert!(cpu.set_attraction(0., 1.) && cpu.set_mesh_rolling_resistance(Some(1. / 64.)));
        let position = v(0.25 + GAP, -0.375, 1.125);
        // Rolling resistance needs a friction mode; without tangential
        // stiffness or damping the single-step law adds no sliding force.
        assert!(cpu.set_friction(Friction {
            coefficient: 0.6,
            stiffness: 0.,
            damping: 0.,
        }));
        if sliding {
            // The torque acts at the full radius, not at the overlap midpoint.
            assert!(cpu.set_multi_step_friction(Friction {
                coefficient: 0.6,
                stiffness: 128.,
                damping: 0.,
            }));
        }
        cpu = scenes::grain(cpu, position, Vec3::ZERO, Vec3::Z, false);
        cpu.add_mesh(scenes::plate(Vec3::ZERO)).unwrap();
        let mut d = Dem::new(&gpu, cpu.clone()).unwrap();
        let frame = Frame {
            position: v(0.25, -0.5, 1.),
            rotation: Quat::new(2., 2., 2., 2.),
        };
        let (velocity, spin) = (v(0.75, 0.5, 0.), 2. * Vec3::Z);
        assert!(cpu.set_mesh_motion(0, frame, velocity, spin));
        assert!(d.set_mesh_motion(0, frame, velocity, spin));
        for _ in 0..3 {
            cpu.step(DT / 4.).unwrap();
            d.step(DT / 4.).unwrap();
            let (actual, expected) = (state!(d.state().unwrap()), state!(&cpu));
            assert!(largest(&actual[0], &expected[0]) < 1e-5);
            assert!(largest(&actual[1], &expected[1]) < 5e-4);
            assert!(actual[1][6].norm() > 1.);
        }

        // A motion outside the f32 range fails the next run, without a change.
        let time = d.time();
        assert!(d.set_mesh_motion(0, frame, 1e40 * Vec3::X, spin));
        assert!(matches!(d.step(DT), Err(Error::InvalidInput(_))));
        assert_eq!(d.time(), time);
        assert!(!d.set_mesh_motion(1, frame, velocity, spin));
        assert!(d.set_mesh_motion(0, frame, velocity, spin));
        d.step(DT).unwrap();
    }
}

// A packed lattice of 16 × 16 × 16 grains with multi-step friction. Each
// interior grain touches six others, so the hash grid, the partner slots and
// their transport between steps all take part. With all pairs, one step
// would test 16.8 million pairs.
fn lattice(side: usize, spacing: f64) -> chrono_rs::dem::Dem {
    lattice_of(RADIUS, side, spacing)
}

fn lattice_of(radius: f64, side: usize, spacing: f64) -> chrono_rs::dem::Dem {
    let half = 0.5 * spacing * side as f64 + 0.25;
    let (min, max) = (v(-half, -half, 0.), v(half, half, 2. * half));
    let mut d =
        chrono_rs::dem::Dem::new(radius, 0.5, 2e4, 20., v(0., 0., -9.81), min, max).unwrap();
    for k in 0..side * side * side {
        let (a, b, c) = (k % side, k / side % side, k / (side * side));
        let at = |n: usize| spacing * (n as f64 + 0.5) - 0.5 * spacing * side as f64;
        let position = v(at(a), at(b), at(c) + half);
        // A deterministic shear field starts every tangential spring.
        let velocity = v(0.05 * (c as f64 - 7.5), -0.03 * (a as f64 - 7.5), 0.);
        d.add_particle(position, velocity).unwrap();
    }
    let friction = Friction {
        coefficient: 0.5,
        stiffness: 1e4,
        damping: 10.,
    };
    assert!(d.set_multi_step_friction(friction));
    d
}

#[test]
fn a_packed_lattice_matches_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    // 0.245 m spacing overlaps neighbors by 5 mm. Positions up to 4 m have an
    // f32 resolution of 4.8e-7 m, 1e-4 of the overlap, so each contact force
    // carries a relative error near 1e-4. Over 64 steps llvmpipe measured
    // 1.5e-6 m, 1.5e-4 m/s and 6.1e-4 rad/s. The limits leave a factor of
    // four for other adapters.
    let limits = [5e-6, 6e-4, 2.5e-3];
    let dt = 1. / 4096.;
    let mut cpu = lattice(16, 0.245);
    let mut grains = Dem::new(&gpu, cpu.clone()).unwrap();
    for steps in [1, 15, 48] {
        grains.run(dt, steps).unwrap();
        for _ in 0..steps {
            cpu.step(dt).unwrap();
        }
        let (actual, expected) = (state!(grains.state().unwrap()), state!(&cpu));
        // Every interior grain touches six neighbors.
        let contacts = grains.state().unwrap().contact_count();
        assert_eq!(contacts, cpu.contact_count());
        assert!(contacts >= 3 * 15 * 16 * 16, "{contacts}");
        let n = cpu.particles().len();
        for (field, limit) in limits.into_iter().enumerate() {
            let pick = |v: &[Vec3]| {
                v[..3 * n]
                    .iter()
                    .skip(field)
                    .step_by(3)
                    .copied()
                    .collect::<Vec<_>>()
            };
            let error = largest(&pick(&actual[0]), &pick(&expected[0]));
            assert!(
                error <= limit,
                "field {field} after {steps} steps: {error:e}"
            );
        }
    }
}

// The device stores positions relative to the centre of a box away from the
// origin, as cell indices and offsets, so its f32 resolution follows the size
// of a cell; absolute f32 positions gave 0.31 at 65 km.
#[test]
fn a_far_box_keeps_the_resolution_of_its_size() {
    let Some(gpu) = common::gpu() else { return };
    for offset in [0., 256., 65536.] {
        let base = lattice(8, 0.245);
        let shift = v(offset, -offset, offset);
        let (lo, hi) = (v(-1.25, -1.25, 0.) + shift, v(1.25, 1.25, 2.5) + shift);
        let mut cpu =
            chrono_rs::dem::Dem::new(RADIUS, 0.5, 2e4, 20., v(0., 0., -9.81), lo, hi).unwrap();
        for p in base.particles() {
            cpu.add_particle(p.position + shift, p.velocity).unwrap();
        }
        let friction = Friction {
            coefficient: 0.5,
            stiffness: 1e4,
            damping: 10.,
        };
        assert!(cpu.set_multi_step_friction(friction));
        let mut grains = Dem::new(&gpu, cpu.clone()).unwrap();
        grains.run(1. / 4096., 16).unwrap();
        for _ in 0..16 {
            cpu.step(1. / 4096.).unwrap();
        }
        let (a, e) = (state!(grains.state().unwrap()), state!(&cpu));
        let error = largest(&a[0], &e[0]);
        assert!(error <= 5e-5, "offset {offset}: {error:e}");
    }
}

// With dyadic positions the cells and offsets of a lattice mirrored in X are
// exact, so after one step the velocities and spins mirror bit for bit.
#[test]
fn a_mirrored_lattice_gives_the_mirrored_bits() {
    let Some(gpu) = common::gpu() else { return };
    let spacing = 251. / 1024.;
    let base = lattice(8, spacing);
    let flip = |u: Vec3| v(-u.x, u.y, u.z);
    // The box of lattice(8, spacing), symmetric in X.
    let half = 0.5 * spacing * 8. + 0.25;
    let (min, max) = (v(-half, -half, 0.), v(half, half, 2. * half));
    let mut mirror =
        chrono_rs::dem::Dem::new(RADIUS, 0.5, 2e4, 20., v(0., 0., -9.81), min, max).unwrap();
    for p in base.particles() {
        mirror
            .add_particle(flip(p.position), flip(p.velocity))
            .unwrap();
    }
    let friction = Friction {
        coefficient: 0.5,
        stiffness: 1e4,
        damping: 10.,
    };
    assert!(mirror.set_multi_step_friction(friction));
    let (mut a, mut b) = (
        Dem::new(&gpu, base).unwrap(),
        Dem::new(&gpu, mirror).unwrap(),
    );
    a.run(1. / 4096., 1).unwrap();
    b.run(1. / 4096., 1).unwrap();
    let (a, b) = (a.state().unwrap().clone(), b.state().unwrap().clone());
    assert!(a.contact_count() > 1000);
    for i in 0..a.particles().len() {
        let (p, q) = (a.particles()[i], b.particles()[i]);
        assert_eq!(p.velocity, flip(q.velocity));
        // Angular velocity is an axial vector.
        let (s, t) = (
            a.angular_velocity(i).unwrap(),
            b.angular_velocity(i).unwrap(),
        );
        assert_eq!(s, v(t.x, -t.y, -t.z));
    }
}

// A wide box keeps its centre at the origin, so a grain near a wall sits
// one half-width from the f32 origin. Cell indices keep the resolution of a
// cell there. llvmpipe measured 2.0e-7 m in position and 1.1e-5 in any field
// at every width; f32 positions in the box frame gave 1.8e-4, 2.5e-3 and
// 0.20 in any field. The limits leave a factor of four for other adapters.
// A grain sums its partners in index order, not in the order in which it
// visits their cells. Each cluster puts three partners of grain c in three
// cells that c visits in increasing index order (dz = -1, then dz = 0 with
// dx = +1, then dz = +1); the mirror in Z keeps the indices and reverses the
// visiting order. Cells are unit cubes for this radius and every position is
// dyadic, so the mirror splits each position into cells and offsets exactly.
// A sum in visiting order gives (f2 + f1) + f0 in the mirror, which differs
// in the last bits from the mirror of (f0 + f1) + f2.
#[test]
fn partners_in_reversed_cells_give_the_mirrored_bits() {
    let Some(gpu) = common::gpu() else { return };
    let radius = 0.3;
    let flip = |u: Vec3| v(u.x, u.y, -u.z);
    let scene = |mirrored: bool| {
        let (min, max) = (v(-1., -2., -4.), v(24., 2., 4.));
        let mut d = chrono_rs::dem::Dem::new(radius, 0.5, 2e4, 20., Vec3::ZERO, min, max).unwrap();
        for k in 0..7 {
            let t = k as f64 / 128.;
            let c = v(3. * k as f64 + 0.5, 0.5, 0.5);
            for offset in [
                Vec3::ZERO,
                v(0.0625 + t, 0.125, -0.53125),
                v(0.5625, -0.09375 + 0.5 * t, 0.0625),
                v(-0.125, 0.03125, 0.53125 - 0.5 * t),
            ] {
                let p = c + offset;
                let p = if mirrored { flip(p) } else { p };
                d.add_particle(p, Vec3::ZERO).unwrap();
            }
        }
        d
    };
    let (mut a, mut b) = (
        Dem::new(&gpu, scene(false)).unwrap(),
        Dem::new(&gpu, scene(true)).unwrap(),
    );
    a.run(1. / 4096., 1).unwrap();
    b.run(1. / 4096., 1).unwrap();
    let (a, b) = (a.state().unwrap().clone(), b.state().unwrap().clone());
    // Three contacts per cluster: each partner touches only c.
    assert_eq!(a.contact_count(), 21);
    for i in 0..a.particles().len() {
        let (p, q) = (a.particles()[i], b.particles()[i]);
        assert_ne!(p.velocity, Vec3::ZERO);
        // The offsets o and 1 - o of a mirrored position round apart after
        // a move, so only the velocities, which hold the force sums, mirror
        // bit for bit.
        assert_eq!(p.velocity, flip(q.velocity), "grain {i}");
    }
}

#[test]
fn a_wide_box_keeps_the_resolution_of_a_cell() {
    let Some(gpu) = common::gpu() else { return };
    for half in [16., 256., 65536.] {
        let base = lattice(8, 0.245);
        // The lattice touches the high X and Y walls.
        let shift = v(half - 1.23, half - 1.23, 0.);
        let (lo, hi) = (v(-half, -half, 0.), v(half, half, 2.46));
        let mut cpu =
            chrono_rs::dem::Dem::new(RADIUS, 0.5, 2e4, 20., v(0., 0., -9.81), lo, hi).unwrap();
        for p in base.particles() {
            cpu.add_particle(p.position + shift, p.velocity).unwrap();
        }
        let friction = Friction {
            coefficient: 0.5,
            stiffness: 1e4,
            damping: 10.,
        };
        assert!(cpu.set_multi_step_friction(friction));
        let mut grains = Dem::new(&gpu, cpu.clone()).unwrap();
        grains.run(1. / 4096., 16).unwrap();
        for _ in 0..16 {
            cpu.step(1. / 4096.).unwrap();
        }
        let (a, e) = (state!(grains.state().unwrap()), state!(&cpu));
        let n = 3 * cpu.particles().len();
        let position = |m: &[Vec3]| m[..n].iter().step_by(3).copied().collect::<Vec<_>>();
        let error = largest(&position(&a[0]), &position(&e[0]));
        let all = largest(&a[0], &e[0]);
        println!("half-width {half} m: position {error:e} m, any field {all:e}");
        assert!(
            error <= 1e-6 && all <= 5e-5,
            "half-width {half} m: {error:e}, {all:e}"
        );
    }
}

// A radius just under a power of two gives cells of 1.0016 diameters, the
// tightest the broadphase allows: touching grains often sit in adjacent
// cells, and the shear field moves grains across cell faces in both
// directions. llvmpipe measured 6.0e-5 after 64 steps. The mirrored lattice
// must give the mirrored bits after one step.
#[test]
fn tight_cells_match_the_cpu_and_mirror_exactly() {
    let Some(gpu) = common::gpu() else { return };
    let (radius, spacing) = (0.1248, 250. / 1024.);
    let mut cpu = lattice_of(radius, 8, spacing);
    let mut grains = Dem::new(&gpu, cpu.clone()).unwrap();
    for steps in [1, 63] {
        grains.run(1. / 4096., steps).unwrap();
        for _ in 0..steps {
            cpu.step(1. / 4096.).unwrap();
        }
        let (a, e) = (state!(grains.state().unwrap()), state!(&cpu));
        assert_eq!(grains.state().unwrap().contact_count(), cpu.contact_count());
        let error = largest(&a[0], &e[0]);
        assert!(error <= 2e-4, "after {steps} steps: {error:e}");
    }
    let base = lattice_of(radius, 8, spacing);
    let flip = |u: Vec3| v(-u.x, u.y, u.z);
    let half = 0.5 * spacing * 8. + 0.25;
    let (min, max) = (v(-half, -half, 0.), v(half, half, 2. * half));
    let mut mirror =
        chrono_rs::dem::Dem::new(radius, 0.5, 2e4, 20., v(0., 0., -9.81), min, max).unwrap();
    for p in base.particles() {
        mirror
            .add_particle(flip(p.position), flip(p.velocity))
            .unwrap();
    }
    let friction = Friction {
        coefficient: 0.5,
        stiffness: 1e4,
        damping: 10.,
    };
    assert!(mirror.set_multi_step_friction(friction));
    let (mut a, mut b) = (
        Dem::new(&gpu, base).unwrap(),
        Dem::new(&gpu, mirror).unwrap(),
    );
    a.run(1. / 4096., 1).unwrap();
    b.run(1. / 4096., 1).unwrap();
    let (a, b) = (a.state().unwrap().clone(), b.state().unwrap().clone());
    for i in 0..a.particles().len() {
        assert_eq!(a.particles()[i].velocity, flip(b.particles()[i].velocity));
        let (s, t) = (
            a.angular_velocity(i).unwrap(),
            b.angular_velocity(i).unwrap(),
        );
        assert_eq!(s, v(t.x, -t.y, -t.z));
    }
}

// The corners of this box are not on cell faces, so each gap to a low face
// needs the offset of the lower corner. A grain that leaves the range of
// exact cell indices fails the step.
#[test]
fn low_faces_off_the_cell_grid_and_the_cell_range() {
    let Some(gpu) = common::gpu() else { return };
    let (min, max) = (v(-1.1, -1.15, 0.3), v(1.3, 1.35, 2.9));
    let mut cpu =
        chrono_rs::dem::Dem::new(RADIUS, 0.5, 2e4, 20., v(0., 0., -9.81), min, max).unwrap();
    // Each grain overlaps one low face by 5 mm.
    for (k, velocity) in [v(-0.1, 0.02, 0.), v(0.03, -0.1, 0.), v(0.01, 0.02, -0.1)]
        .into_iter()
        .enumerate()
    {
        let mut at = v(0., 0.1, 1.6);
        at[k] = min[k] + RADIUS - 0.005;
        cpu.add_particle(at, velocity).unwrap();
    }
    let mut grains = Dem::new(&gpu, cpu.clone()).unwrap();
    grains.run(1. / 4096., 16).unwrap();
    for _ in 0..16 {
        cpu.step(1. / 4096.).unwrap();
    }
    let (a, e) = (state!(grains.state().unwrap()), state!(&cpu));
    let error = largest(&a[0], &e[0]).max(largest(&a[1], &e[1]) / 100.);
    assert!(error <= 1e-5, "{error:e}");

    // 2^24 cells of 0.5 m are 8,389 km.
    let mut far = scenes::solver(2000., 0., Vec3::ZERO);
    far.add_particle(v(0., 0., 1.), v(1e9, 0., 0.)).unwrap();
    let mut grains = Dem::new(&gpu, far).unwrap();
    let before = grains.particles().to_vec();
    assert!(matches!(grains.run(0.01, 1), Err(Error::NonFinite)));
    assert_eq!(grains.particles(), &before[..]);
}

// Print the time per step. Every grain of the lattice keeps its six
// neighbors, which the partner counts confirm.
#[test]
fn large_packings_scale_linearly() {
    let Some(gpu) = common::gpu() else { return };
    for side in [16, 32] {
        let mut grains = Dem::new(&gpu, lattice(side, 0.245)).unwrap();
        grains.run(1. / 4096., 1).unwrap();
        let start = std::time::Instant::now();
        grains.run(1. / 4096., 16).unwrap();
        let per_step = start.elapsed().as_secs_f64() / 16.;
        println!(
            "{} grains: {:.3} ms per step",
            side * side * side,
            1e3 * per_step
        );
        let contacts = grains.state().unwrap().contact_count();
        assert_eq!(contacts, 3 * (side - 1) * side * side);
    }
}

// The passes of a step add the contacts of one grain in turn. This free grain
// touches a partner, a box face, a plane, a sphere and a mesh together, so a
// pass that loses the sums of the pass before it changes the motion.
#[test]
fn one_grain_keeps_the_loads_of_every_pass() {
    let Some(gpu) = common::gpu() else { return };
    let mut cpu = scenes::solver(2048., 8., Vec3::ZERO);
    assert!(cpu.set_multi_step_friction(Friction {
        coefficient: 0.8,
        stiffness: 128.,
        damping: 0.,
    }));
    cpu.add_plane(Plane {
        position: Vec3::Z,
        normal: Vec3::Z,
        velocity: Vec3::ZERO,
        spin: 0.,
    })
    .unwrap();
    let at = v(GAP - 2., 0.125, 1. + GAP);
    cpu.add_sphere(Sphere {
        center: at - v(0., 0.375 + GAP, 0.),
        radius: 0.375,
        mass: 1.5,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
        outward: false,
        fixed: true,
    })
    .unwrap();
    let mut plate = scenes::plate(Vec3::ZERO);
    plate.frame.position = v(-2.25, -0.125, 1.);
    cpu.add_mesh(plate).unwrap();
    for (offset, velocity, spin) in [
        (0., v(0.25, 0.125, -0.125), v(1., 2., 3.)),
        (RADIUS + GAP, v(-0.125, 0., 0.25), v(-2., 1., 0.)),
    ] {
        cpu = scenes::grain(cpu, at + v(0., offset, 0.), velocity, spin, false);
    }
    let mut probe = cpu.clone();
    probe.step(1. / 4096.).unwrap();
    assert_eq!(probe.contact_count(), 1);
    let loads = [
        probe.wall_forces()[0],
        probe.plane_forces()[0],
        probe.sphere_forces()[0],
        probe.mesh_forces()[0],
    ];
    assert!(loads.iter().all(|f| f.norm() > 1.), "{loads:?}");
    let scene = Scene {
        name: "every pass",
        cpu,
        dt: 1. / 4096.,
        batches: &[1, 2, 4],
        state: 1e-5,
        load: 1e-3,
    };
    compare(&gpu, scene, 0);
}

// Grain 1 keeps a loaded spring with grain 2 while grain 0 arrives, touches
// and leaves. The new partner takes the first slot of grain 1, so the spring
// with grain 2 moves to the second slot and back, and must follow its
// partner index.
#[test]
fn springs_follow_their_partner_when_slots_shift() {
    let Some(gpu) = common::gpu() else { return };
    let (min, max) = (v(-2., -2., 0.), v(2., 2., 3.));
    let mut cpu = chrono_rs::dem::Dem::new(RADIUS, 0.5, 2000., 4., Vec3::ZERO, min, max).unwrap();
    for (position, velocity) in [
        (v(-0.31, 0., 1.), v(2., 0.01, 0.)),
        (v(0., 0., 1.), v(0., -0.05, 0.)),
        (v(0.24, 0., 1.), v(0., 0.05, 0.)),
    ] {
        cpu.add_particle(position, velocity).unwrap();
    }
    let friction = Friction {
        coefficient: 0.5,
        stiffness: 1000.,
        damping: 2.,
    };
    assert!(cpu.set_multi_step_friction(friction));
    let mut probe = cpu.clone();
    let mut touched = false;
    for _ in 0..96 {
        probe.step(1. / 1024.).unwrap();
        touched |= probe.contact_count() == 2;
    }
    assert!(
        touched && probe.contact_count() == 1,
        "grain 0 must arrive and leave"
    );
    let scene = Scene {
        name: "partners",
        cpu,
        dt: 1. / 1024.,
        batches: &[1, 31, 32, 32],
        state: 1e-5,
        load: 1e-4,
    };
    compare(&gpu, scene, 0);
}

// Grain 0 sits in a ring of touching grains, next to two fixed grains.
// Twelve partners fill every slot of grain 0; a thirteenth must fail the step
// without a change, never drop a spring. The fixed pair touches but does not
// interact, so it counts in neither solver; a fixed grain that touches a free
// one counts in both.
#[test]
fn a_thirteenth_partner_fails_and_twelve_fill_the_slots() {
    let Some(gpu) = common::gpu() else { return };
    let ring = |n: usize| {
        let (min, max) = (v(-1., -1., 0.), v(1., 1., 2.));
        let mut cpu =
            chrono_rs::dem::Dem::new(RADIUS, 0.5, 2e4, 20., Vec3::ZERO, min, max).unwrap();
        cpu.add_particle(v(0., 0., 1.), v(0.01, 0., 0.)).unwrap();
        for k in 0..n {
            let angle = std::f64::consts::TAU * k as f64 / n as f64;
            let at = v(angle.cos(), angle.sin(), 0.) * (1.8 * RADIUS);
            cpu.add_particle(at + v(0., 0., 1.), v(0., 0.02, 0.))
                .unwrap();
        }
        // Two fixed grains outside the ring touch each other, and the first
        // touches the ring grain on the X axis.
        cpu.add_particle(v(0.43, 0., 1.), Vec3::ZERO).unwrap();
        cpu.add_particle(v(0.63, 0., 1.), Vec3::ZERO).unwrap();
        let count = cpu.particles().len();
        assert!(cpu.set_fixed(count - 2, true) && cpu.set_fixed(count - 1, true));
        let friction = Friction {
            coefficient: 0.5,
            stiffness: 1e4,
            damping: 10.,
        };
        assert!(cpu.set_multi_step_friction(friction));
        cpu
    };
    let mut cpu = ring(12);
    let mut grains = Dem::new(&gpu, cpu.clone()).unwrap();
    for _ in 0..4 {
        cpu.step(DT / 64.).unwrap();
    }
    grains.run(DT / 64., 4).unwrap();
    let expected = cpu.contact_count();
    // Twelve spokes, two neighbors on each side of each ring grain, and the
    // fixed grain that touches the ring.
    assert_eq!(expected, 37);
    assert_eq!(grains.state().unwrap().contact_count(), expected);
    let (a, e) = (state!(grains.state().unwrap()), state!(&cpu));
    assert!(largest(&a[0], &e[0]) < 1e-5);

    let mut grains = Dem::new(&gpu, ring(13)).unwrap();
    let before = grains.particles().to_vec();
    assert!(matches!(grains.run(DT / 64., 2), Err(Error::TooLarge(_))));
    assert_eq!(grains.particles(), &before[..]);
}

// A failed grain leaves a zero state with its failure code. Later steps of
// the batch must not count it as a partner: here it would be the thirteenth
// partner of the grain at the origin and change NonFinite into TooLarge.
#[test]
fn a_failed_grain_keeps_its_reason_for_the_batch() {
    let Some(gpu) = common::gpu() else { return };
    let (min, max) = (v(-1., -1., -1.), v(1., 1., 1.));
    let mut cpu = chrono_rs::dem::Dem::new(RADIUS, 0.5, 1e-9, 0., Vec3::ZERO, min, max).unwrap();
    cpu.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
    for k in 0..12 {
        let angle = std::f64::consts::TAU * k as f64 / 12.;
        let at = v(angle.cos(), angle.sin(), 0.) * (1.8 * RADIUS);
        cpu.add_particle(at, Vec3::ZERO).unwrap();
    }
    // Its next position overflows f32 in the first step.
    cpu.add_particle(v(0.7, 0.7, 0.7), v(1e38, 0., 0.)).unwrap();
    let mut grains = Dem::new(&gpu, cpu).unwrap();
    let before = grains.particles().to_vec();
    let result = grains.run(8., 3);
    assert!(matches!(result, Err(Error::NonFinite)), "{result:?}");
    assert_eq!(grains.particles(), &before[..]);
}

// The unit tests of chrono_rs::dem::device cover each rejected value.
#[test]
fn unusable_scenes_and_steps_are_rejected() {
    let Some(gpu) = common::gpu() else { return };
    let base = scenes::impact(Integrator::CenteredDifference);
    let mut far = base.clone();
    far.add_particle(1e40 * Vec3::X, Vec3::ZERO).unwrap();
    assert!(matches!(Dem::new(&gpu, far), Err(Error::InvalidInput(_))));
    // 1,500 coincident grains fit the bounded shear history, but each one
    // touches more than twelve others, so the step fails without a change.
    let mut crowd = scenes::sphere().cpu;
    for _ in 0..1500 {
        crowd.add_particle(Vec3::Z, Vec3::ZERO).unwrap();
    }
    let before = crowd.particles().to_vec();
    let mut crowd = Dem::new(&gpu, crowd).unwrap();
    // Later steps of a batch keep the reason of the failure.
    assert!(matches!(crowd.run(DT, 3), Err(Error::TooLarge(_))));
    assert!(matches!(crowd.run(DT, 1), Err(Error::TooLarge(_))));
    assert_eq!(crowd.particles(), &before[..]);
    // Without a history, the wall reactions exceed a storage binding.
    let mut large = base.clone();
    for _ in 0..1_400_000 {
        large.add_particle(Vec3::Z, Vec3::ZERO).unwrap();
    }
    assert!(matches!(Dem::new(&gpu, large), Err(Error::TooLarge(_))));
    // Fixed grains do not separate: a grain near 257 of them at one point
    // would scan them all in each step.
    let mut fixed = base.clone();
    for _ in 0..=chrono_rs::dem::MAX_FIXED_PER_CELL {
        let id = fixed.add_particle(Vec3::Z, Vec3::ZERO).unwrap();
        assert!(fixed.set_fixed(id, true));
    }
    assert!(matches!(Dem::new(&gpu, fixed), Err(Error::TooLarge(_))));

    let mut d = Dem::new(&gpu, base).unwrap();
    for (dt, steps) in [(0., 1), (f64::NAN, 1), (1e-80, 1), (DT, 0), (DT, 4097)] {
        assert!(matches!(d.run(dt, steps), Err(Error::InvalidInput(_))));
    }
    assert_eq!(d.time(), 0.);
    d.run(1e-6, 4096).unwrap();
}

#[test]
fn the_state_continues_on_the_cpu() {
    let Some(gpu) = common::gpu() else { return };
    for mut scene in [scenes::sphere(), scenes::mixed(true)] {
        let mut d = Dem::new(&gpu, scene.cpu.clone()).unwrap();
        d.run(scene.dt, 3).unwrap();
        let mut resumed = d.state().unwrap().clone();
        assert!(resumed.checkpoint().is_some());
        for _ in 0..3 {
            scene.cpu.step(scene.dt).unwrap();
        }
        // Steps on the CPU use the shear springs that the GPU loaded.
        for _ in 0..3 {
            scene.cpu.step(scene.dt).unwrap();
            resumed.step(scene.dt).unwrap();
        }
        let (actual, expected) = (state!(&resumed), state!(&scene.cpu));
        assert!(
            largest(&actual[0], &expected[0]) < scene.state,
            "{}",
            scene.name
        );
        assert!(
            largest(&actual[1], &expected[1]) < scene.load,
            "{}",
            scene.name
        );
    }
}
