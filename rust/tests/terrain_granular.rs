//! Replays terrain-granular.csv and terrain-granular.txt (GranularTerrain.cpp,
//! src/tests/rust/terrain-granular.sh). The points of the C++ standard library
//! come from the table: they feed the samplers of the port, which checks the
//! centre of every layer that it asks for. The sampler of the port draws the
//! same points.
use chrono_rs::joints::Solver;
use chrono_rs::math::Vec3;
use chrono_rs::physics::{Body, HertzMaterial, Nsc, Smc, System};
use chrono_rs::terrain::{
    GranularMaterial, GranularTerrain, GRANULAR_PARTICLE_TAG, MAX_GRANULAR_PARTICLES,
};
use std::sync::Arc;

const CSV: &str = include_str!("terrain-granular.csv");
const TEXT: &str = include_str!("terrain-granular.txt");
const CENTER: Vec3 = Vec3::new(1., 2., 0.5);
const RADIUS: f64 = 0.03;
const DENSITY: f64 = 2000.;
// Points of the sampler of the port: equal with the C library of the table,
// the last digits of a sine can differ with another one.
const OWN_TOL: f64 = 1e-13;
// Sums of a few terms near 2 m.
const TOL: f64 = 1e-15;
// Position (m), velocity (m/s), quaternion and angular velocity (rad/s) of the
// steps. The smooth forces are explicit; the 50 PSOR sweeps of the non-smooth
// steps accumulate rounding, most of it in the spin of a 30 mm sphere.
const SMC_TOL: [f64; 4] = [1e-14, 1e-12, 1e-12, 1e-10];
const NSC_TOL: [f64; 4] = [1e-12, 1e-10, 1e-11, 1e-9];

fn rows(scene: usize, kind: usize) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == scene as f64 && r[1] == kind as f64)
        .map(|r| r[2..].to_vec())
        .collect()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn array(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[track_caller]
fn close(a: &[f64], b: &[f64], tol: f64) -> f64 {
    assert_eq!(a.len(), b.len());
    let e = a
        .iter()
        .zip(b)
        .fold(0., |e: f64, (a, b)| e.max((a - b).abs()));
    assert!(e <= tol, "{e:e}: {a:?} {b:?}");
    e
}

// The recorded points at the height of the layer that is asked for.
fn layers(points: Vec<Vec3>, x: f64) -> impl FnMut(Vec3, Vec3, f64) -> Option<Vec<Vec3>> {
    move |center, half, separation| {
        assert!((center.x - x).abs() <= TOL && (center.y - CENTER.y).abs() <= TOL);
        assert!(half.z == 0. && (separation - 2. * 1.001 * RADIUS).abs() <= TOL);
        let layer: Vec<_> = points.iter().copied().filter(|p| p.z == center.z).collect();
        for p in &layer {
            assert!((p.x - center.x).abs() <= half.x + 1e-12);
            assert!((p.y - center.y).abs() <= half.y + 1e-12);
        }
        Some(layer)
    }
}

struct Scene {
    system: System,
    terrain: GranularTerrain,
}

fn scene(id: usize, quirks: bool) -> Scene {
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    if id == 2 {
        assert!(system.set_smc(Some(Smc::default())));
    } else {
        assert!(system.set_nsc(Some(Nsc::default())));
        system.joint_solver = Solver::ChronoPsor;
    }
    let mut terrain = GranularTerrain::new(&mut system);
    terrain.set_compiled_quirks(quirks);
    let (mut length, mut width, mut count, mut velocity) = (0.4, 0.3, 2, Vec3::ZERO);
    match id {
        0 => {
            assert!(terrain.set_min_particles(90));
            terrain.set_visualization(true);
        }
        1 => {
            assert!(terrain.set_rough_surface(4, 3));
            assert!(terrain.set_collision_envelope(0.004));
            terrain.register_friction_functor(Some(Arc::new(|p: Vec3| {
                (0.5 + 0.1 * p.x - 0.2 * p.y) as f32
            })));
            velocity = Vec3::new(0.1, 0.2, -0.3);
        }
        2 => {
            let material = GranularMaterial {
                friction: 0.5,
                restitution: 0.25,
                hertz: HertzMaterial {
                    young: 1e6,
                    poisson: 0.3,
                },
                ..GranularMaterial::default()
            };
            assert!(terrain.set_contact_material(&mut system, material));
            assert!(terrain.set_collision_envelope(0.01));
            terrain.set_verbose(true);
            velocity = Vec3::new(0.4, 0.2, -2.);
        }
        _ => {
            (length, width, count) = (0.6, 0.5, 1);
            velocity = Vec3::new(1.5, 1., -1.);
        }
    }
    let points = rows(id, 1).iter().map(|r| vec3(&r[2..])).collect();
    assert!(terrain.initialize_with(
        &mut system,
        CENTER,
        length,
        width,
        count,
        RADIUS,
        DENSITY,
        velocity,
        &mut layers(points, CENTER.x),
    ));
    match id {
        0 => {
            let mut extra = Body::new(1., Vec3::new(0.5, 0.5, 0.52)).unwrap();
            extra.set_tag(150);
            system.add_body(extra);
        }
        2 => {
            let mut tracked = Body::new(1., Vec3::new(0.9, 2., 1.)).unwrap();
            tracked.velocity = Vec3::new(4., 0., 0.);
            let id = system.add_body(tracked);
            let down = Vec3::new(0., 0.2, -3.);
            assert!(terrain.set_moving_patch(&system, id, 0.25, 0.15, down));
        }
        _ => {}
    }
    Scene { system, terrain }
}

fn queries(s: &Scene, rows: &[Vec<f64>]) {
    for r in rows {
        let loc = vec3(r);
        let mut v = array(s.terrain.point(&s.system, loc)).to_vec();
        v.push(s.terrain.height(&s.system, loc));
        v.extend(array(s.terrain.normal(loc)));
        v.push(f64::from(s.terrain.coefficient_friction(loc)));
        assert_eq!(v, r[3..]);
    }
}

fn contacts(s: &Scene, rows: &[Vec<f64>], probe: usize) {
    let hits = s.terrain.boundary_contacts(&s.system);
    let rows: Vec<_> = rows.iter().filter(|r| r[0] == probe as f64).collect();
    assert_eq!(hits.len(), rows.len());
    for (h, r) in hits.iter().zip(rows) {
        assert_eq!((h.a, h.b), (0, r[1] as usize));
        let c = &h.contact;
        let mut v = array(c.normal).to_vec();
        v.extend(array(c.point_a));
        v.extend(array(c.point_b));
        v.extend([c.depth, c.effective_radius]);
        close(&v, &r[2..], TOL);
    }
}

#[test]
fn initialize_matches_the_compiled_class() {
    for id in 0..4 {
        let s = scene(id, true);
        let t = &s.terrain;
        let set = [
            t.patch_front(),
            t.patch_rear(),
            t.patch_left(),
            t.patch_right(),
            t.patch_bottom(),
            t.particle_count() as f64,
            t.collision_envelope().unwrap(),
        ];
        assert_eq!(set.to_vec(), rows(id, 0)[0]);
        let ground = s.system.body(t.ground_body()).unwrap();
        assert!(ground.fixed && ground.name() == "ground" && ground.position == CENTER);
        let particles = rows(id, 1);
        assert_eq!(particles.len(), t.particle_count());
        assert_eq!(t.particle_bodies(), 1..particles.len() + 1);
        for r in particles {
            let b = s.system.body(r[0] as usize).unwrap();
            assert_eq!(f64::from(b.tag()), r[1]);
            assert_eq!(array(b.position), r[2..5]);
            assert_eq!(array(b.velocity), r[5..8]);
            assert_eq!([b.mass(), b.inertia.x], r[8..10]);
            assert_eq!(b.radius, RADIUS);
        }
        let (centers, radius) = t.fixed_spheres();
        let mut shapes: Vec<Vec<f64>> = centers
            .into_iter()
            .map(|c| vec![0., c.x, c.y, c.z, radius])
            .collect();
        if let Some((c, l)) = t.boundary_box() {
            shapes.push(vec![1., c.x, c.y, c.z, l.x, l.y, l.z]);
        }
        assert_eq!(shapes, rows(id, 2));
        assert_eq!(t.visualization(), id == 0);
        queries(&s, &rows(id, 3)[..2]);
    }
}

fn put(s: &mut Scene, places: &[(usize, [f64; 3])]) {
    for &(i, p) in places {
        s.system.body_mut(i).unwrap().position = vec3(&p);
    }
}

#[test]
fn own_layers_are_those_of_the_compiled_sampler() {
    for (id, length, width, layers, least) in [
        (0, 0.4, 0.3, 2, 90),
        (1, 0.4, 0.3, 2, 0),
        (3, 0.6, 0.5, 1, 0),
    ] {
        let (mut s, mut t) = plain();
        assert!(t.set_min_particles(least));
        assert!(t.initialize(
            &mut s,
            CENTER,
            length,
            width,
            layers,
            RADIUS,
            DENSITY,
            Vec3::ZERO
        ));
        let particles = rows(id, 1);
        assert_eq!(t.particle_count(), particles.len());
        for r in particles {
            let b = s.body(r[0] as usize).unwrap();
            close(&array(b.position), &r[2..5], OWN_TOL);
        }
    }
    // The relocated particles; the steps before are those of the replay.
    replay(2, 300, 2e-4, true);
}

#[test]
fn boundary_contacts_match_the_compiled_callback() {
    let at = |z: f64| 0.5 + z;
    let mut s = scene(0, true);
    let walls = [
        (1, [1., 2., at(0.02)]),
        (2, [0.95, 2.125, at(0.2)]),
        (3, [0.95, 1.875, at(0.2)]),
        (4, [1.175, 2., at(0.2)]),
        (5, [0.825, 2., at(0.2)]),
        (6, [1.18, 2.13, at(0.0325)]),
    ];
    put(&mut s, &walls);
    let table = rows(0, 4);
    contacts(&s, &table, 0);
    // The body with tag 150 is not a particle of the terrain: by default its
    // three contacts, up to 1.38 m deep, are left out.
    s.terrain.set_compiled_quirks(false);
    let hits = s.terrain.boundary_contacts(&s.system);
    assert_eq!(hits.len() + 3, table.len());
    assert!(hits
        .iter()
        .all(|h| s.terrain.particle_bodies().contains(&h.b)));

    // Without a particle above the bottom the compiled point is the origin and
    // its height the radius; the port answers with the bottom.
    let n = s.terrain.particle_count();
    for i in 1..=n {
        put(&mut s, &[(i, [1., 2., at(-0.1 * i as f64)])]);
    }
    put(&mut s, &[(n + 1, [0., 0., -99.])]);
    let loc = Vec3::new(1.5, 2.5, 1.);
    assert_eq!(s.terrain.point(&s.system, loc), Vec3::new(1.5, 2.5, 0.5));
    assert_eq!(s.terrain.height(&s.system, loc), 0.5);
    s.terrain.set_compiled_quirks(true);
    queries(&s, &rows(0, 3)[2..]);

    let mut s = scene(1, true);
    let table = rows(1, 4);
    let between = [
        (1, [0.94, 2.01, at(0.085)]),
        (2, [1., 1.93, at(0.035)]),
        (3, [1.195, 2.145, at(0.08)]),
        (4, [0.805, 1.855, at(0.0899)]),
        (5, [0.81, 1.86, at(0.0901)]),
    ];
    put(&mut s, &between);
    contacts(&s, &table, 0);
    s.terrain.set_compiled_quirks(false);
    contacts(&s, &table, 0);
    let past = [
        (1, [0.7, 2., at(0.05)]),
        (2, [1.31, 2., at(0.05)]),
        (3, [1., 2.31, at(0.05)]),
    ];
    put(&mut s, &past);
    // The spheres at x = 0.667 and 1.333 do not exist: the contacts of bodies 1
    // and 2 with them are compiled only.
    let hits = s.terrain.boundary_contacts(&s.system);
    let probe = table.iter().filter(|r| r[0] == 1.).count();
    assert_eq!(hits.len() + 2, probe);
    s.terrain.set_compiled_quirks(true);
    contacts(&s, &table, 1);
}

// Largest errors of the positions, velocities, rotations and angular velocities.
// With `own` the sampler of the port draws the relocated points.
fn replay(id: usize, steps: usize, dt: f64, own: bool) -> [f64; 4] {
    let mut s = scene(id, true);
    let (moves, places, states) = (rows(id, 5), rows(id, 6), rows(id, 7));
    let mut worst = [0_f64; 4];
    for step in 1..=steps {
        let time = s.system.time();
        let of_step = |r: &&Vec<f64>| r[0] == step as f64;
        let placed: Vec<_> = places.iter().filter(of_step).collect();
        let points = placed.iter().map(|r| vec3(&r[2..])).collect();
        let x = s.terrain.patch_front() + 0.075;
        let moved = if own {
            s.terrain.synchronize(&mut s.system, time)
        } else {
            s.terrain
                .synchronize_with(&mut s.system, time, &mut layers(points, x))
        }
        .unwrap();
        assert_eq!(moved, s.terrain.patch_moved());
        assert_eq!(moved, !placed.is_empty());
        if let Some(r) = moves.iter().find(of_step) {
            let v = [
                f64::from(u8::from(moved)),
                s.terrain.patch_front(),
                s.terrain.patch_rear(),
            ];
            assert_eq!(v, r[1..]);
        } else {
            assert!(!moved);
        }
        for r in placed {
            let b = s.system.body(r[1] as usize).unwrap();
            close(&array(b.position), &r[2..5], if own { OWN_TOL } else { 0. });
            assert_eq!(array(b.velocity), r[5..8]);
        }
        s.terrain.step(&mut s.system, dt).unwrap();
        for r in states.iter().filter(of_step) {
            let b = s.system.body(r[1] as usize).unwrap();
            let q = b.orientation;
            for (e, (a, b)) in worst.iter_mut().zip([
                (array(b.position).to_vec(), &r[2..5]),
                (array(b.velocity).to_vec(), &r[5..8]),
                (vec![q.w, q.x, q.y, q.z], &r[8..12]),
                (array(b.angular_velocity).to_vec(), &r[12..15]),
            ]) {
                *e = e.max(close(&a, b, f64::INFINITY));
            }
        }
    }
    if id == 2 {
        let text = s.terrain.take_messages();
        assert_eq!(text, TEXT.lines().collect::<Vec<_>>());
        assert!(s.terrain.take_messages().is_empty());
    }
    worst
}

#[test]
fn moving_patch_follows_the_compiled_smc_steps() {
    // The spheres hit the bottom and each other, and spin.
    assert!(rows(2, 7).iter().any(|r| r[4] < 0.53 && r[7] > 0.));
    assert!(rows(2, 7).iter().any(|r| r[12].abs() > 10.));
    let worst = replay(2, 300, 2e-4, false);
    println!("SMC {worst:?}");
    assert!(worst.iter().zip(SMC_TOL).all(|(e, tol)| *e <= tol));
}

#[test]
fn thrown_layer_follows_the_compiled_nsc_steps() {
    let worst = replay(3, 100, 2e-3, false);
    println!("NSC {worst:?}");
    assert!(worst.iter().zip(NSC_TOL).all(|(e, tol)| *e <= tol));
}

fn plain() -> (System, GranularTerrain) {
    let mut system = System::new(Vec3::new(0., 0., -9.81));
    assert!(system.set_nsc(Some(Nsc::default())));
    system.joint_solver = Solver::ChronoPsor;
    let terrain = GranularTerrain::new(&mut system);
    (system, terrain)
}

fn start(t: &mut GranularTerrain, s: &mut System, size: [f64; 2], layers: u32, r: f64) -> bool {
    t.initialize(s, CENTER, size[0], size[1], layers, r, DENSITY, Vec3::ZERO)
}

// The sampler of the port: separated points inside the walls, layer by layer,
// and the same ones on every run.
#[test]
fn poisson_layers_fill_the_container() {
    let (mut s, mut t) = plain();
    assert!(t.set_min_particles(100));
    assert!(start(&mut t, &mut s, [0.4, 0.3], 1, RADIUS));
    let n = t.particle_count();
    assert!((100..140).contains(&n), "{n}");
    assert_eq!(s.bodies().len(), n + 1);
    let (mut other, mut again) = plain();
    assert!(again.set_min_particles(100));
    assert!(start(&mut again, &mut other, [0.4, 0.3], 1, RADIUS));
    for (i, b) in s.bodies().iter().enumerate().skip(1) {
        let p = b.position;
        assert_eq!(p, other.bodies()[i].position);
        assert_eq!(b.tag(), GRANULAR_PARTICLE_TAG + i as i32 - 1);
        assert!((p.x - 1.).abs() <= 0.2 - RADIUS && (p.y - 2.).abs() <= 0.15 - RADIUS);
        for c in &s.bodies()[1..i] {
            assert!((p - c.position).norm() >= 2. * RADIUS * 1.001 - 1e-12);
        }
    }
    // GetPoint and GetHeight are the top of the highest particle.
    let top = s.bodies()[1..]
        .iter()
        .fold(0., |z: f64, b| z.max(b.position.z));
    assert_eq!(t.height(&s, Vec3::ZERO), top + RADIUS);
    assert_eq!(t.point(&s, Vec3::ZERO).z, top + RADIUS);
}

#[test]
fn moving_patch_relocates_the_particles_behind_the_rear_wall() {
    let (mut s, mut t) = plain();
    assert!(start(&mut t, &mut s, [0.4, 0.3], 2, RADIUS));
    let tracked = s.add_body(Body::new(1., Vec3::new(1.1, 2., 1.)).unwrap());
    assert!(t.set_moving_patch(&s, tracked, 0.1, 0.15, Vec3::X));
    // 0.1 m from the front wall is not closer than the buffer.
    s.body_mut(tracked).unwrap().position.x = t.patch_front() - 0.1 - 1e-9;
    assert_eq!(t.synchronize(&mut s, 0.), Some(false));
    s.body_mut(tracked).unwrap().position.x = t.patch_front() - 0.1 + 1e-9;
    let before: Vec<_> = s.bodies().iter().map(|b| b.position).collect();
    assert_eq!(t.synchronize(&mut s, 0.), Some(true));
    assert!(t.patch_moved());
    close(&[t.patch_front(), t.patch_rear()], &[1.35, 0.95], TOL);
    let mut moved = 0;
    for i in t.particle_bodies() {
        let b = &s.bodies()[i];
        if before[i].x - RADIUS < t.patch_rear() {
            moved += 1;
            assert!(b.position.x >= 1.2 + RADIUS && b.position.x <= 1.35 - RADIUS);
            assert_eq!(b.velocity, Vec3::X);
        } else {
            assert_eq!(b.position, before[i]);
            assert_eq!(b.velocity, Vec3::ZERO);
        }
    }
    assert!(moved > 5);
    assert_eq!(s.bodies()[0].position, CENTER + Vec3::X * 0.15);
    assert_eq!(t.synchronize(&mut s, 0.), Some(false));
    assert!(!t.patch_moved());
}

#[test]
fn refusals_leave_the_terrain_and_the_system_unchanged() {
    let (mut s, mut t) = plain();
    let m = GranularMaterial::default();
    assert_eq!(*t.contact_material(), m);
    assert_eq!(t.coefficient_friction(Vec3::ZERO), 0.9);
    assert!(t.patch_front().is_nan() && t.collision_envelope().is_none());
    assert_eq!((t.particle_count(), t.boundary_contacts(&s).len()), (0, 0));
    assert_eq!(t.synchronize(&mut s, 0.), None);
    for bad in [
        GranularMaterial {
            friction: -0.1,
            ..m
        },
        GranularMaterial {
            friction: f32::NAN,
            ..m
        },
        GranularMaterial {
            restitution: 1.1,
            ..m
        },
        GranularMaterial {
            cohesion_impulse: -1.,
            ..m
        },
    ] {
        assert!(!t.set_contact_material(&mut s, bad));
    }
    assert_eq!(*t.contact_material(), m);
    assert!(!t.set_collision_envelope(f64::NAN));
    assert!(!t.set_min_particles(MAX_GRANULAR_PARTICLES + 1));
    assert!(!t.set_rough_surface(1, 3) && !t.set_rough_surface(3, 1));
    assert!(!t.set_rough_surface(u32::MAX, u32::MAX));
    let moving = |t: &mut GranularTerrain, s: &System, body, shift| {
        t.set_moving_patch(s, body, 0.1, shift, Vec3::ZERO)
    };
    assert!(!moving(&mut t, &s, 0, 0.1) && !moving(&mut t, &s, 1, 0.1));
    let body = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
    assert!(!moving(&mut t, &s, body, 0.) && !moving(&mut t, &s, body, f64::INFINITY));

    let nan = f64::NAN;
    for (size, r) in [
        ([0., 0.3], RADIUS),
        ([0.4, nan], RADIUS),
        ([0.4, 0.3], 0.),
        ([0.4, 0.3], -RADIUS),
        // No room between the walls, and more particles than the limit.
        ([0.06, 0.3], RADIUS),
        ([40., 30.], RADIUS),
        ([1e300, 1e300], RADIUS),
    ] {
        assert!(!start(&mut t, &mut s, size, 1, r), "{size:?} {r}");
    }
    assert!(!start(&mut t, &mut s, [0.4, 0.3], u32::MAX, RADIUS));
    let mut outside = |c: Vec3, _: Vec3, _: f64| Some(vec![c + Vec3::X]);
    let mut none = |_: Vec3, _: Vec3, _: f64| Some(vec![]);
    for sample in [
        &mut outside as &mut chrono_rs::terrain::LayerSampler,
        &mut none,
    ] {
        let size = (0.4, 0.3);
        assert!(!t.initialize_with(
            &mut s,
            CENTER,
            size.0,
            size.1,
            1,
            RADIUS,
            DENSITY,
            Vec3::ZERO,
            sample
        ));
    }
    assert_eq!(s.bodies().len(), 2);
    assert_eq!(s.bodies()[0].position, Vec3::ZERO);

    // A negative envelope selects the default of 5% of the radius.
    assert!(t.set_collision_envelope(0.01) && t.set_collision_envelope(-1.));
    assert!(start(&mut t, &mut s, [0.4, 0.3], 1, RADIUS));
    assert_eq!(t.collision_envelope(), Some(0.05 * RADIUS));
    let n = s.bodies().len();
    assert!(!start(&mut t, &mut s, [0.4, 0.3], 1, RADIUS));
    assert!(!t.set_contact_material(&mut s, m) && !t.set_collision_envelope(0.));
    assert!(!t.set_min_particles(1) && !t.set_rough_surface(3, 3));
    // The first particle, and a shift without room for one.
    assert!(!moving(&mut t, &s, 2, 0.1) && !moving(&mut t, &s, body, 2. * RADIUS));
    assert_eq!(s.bodies().len(), n);
    let before: Vec<_> = s.bodies().iter().map(|b| b.position).collect();
    assert!(t.step(&mut s, nan).is_err());
    assert!(s.custom_contacts().is_empty());
    assert!(before.iter().eq(s.bodies().iter().map(|b| &b.position)));
    // A system without the particles.
    let (mut empty, _) = plain();
    assert_eq!(t.synchronize(&mut empty, 0.), None);
}
