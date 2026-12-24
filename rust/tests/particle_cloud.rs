//! ChParticleCloud and ChIndexedParticles as a [ParticleCloud] of bodies in the SMC step of `physics::System`.
//! Reference: src/tests/rust/particle-cloud.sh, which writes rust/tests/particle-cloud.csv: spheres of radius 0.1 m
//! on a fixed box (top face z = 0) with the Hooke law of ChContactForcePhysicalSMC, step 1e-3 s, 300 steps per
//! scene, the exact sphere-plane and sphere-sphere witnesses of its narrowphase callback. Rows: scene, step,
//! particle, position, rotation (w, x, y, z), velocity and angular velocity in world axes; step -2 holds the
//! particles right after ResizeNparticles and step -1 the getters of each cloud.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{
        Body, ColorCallback, Material, MeshContactMode, ParticleCloud, PhysicalSmcLaw, Smc,
        SmcMaterial, System, VisibilityCallback, MAX_PARTICLES,
    },
};

const DT: f64 = 1e-3;
const STEPS: usize = 300;
const RADIUS: f64 = 0.1;
const TABLE: &str = include_str!("particle-cloud.csv");
/// Relative bound of the replay. The particle bodies run the body equations of motion, whose rounding differs from
/// that of ChParticleCloud in the order of a few operations (ChParticleCloud::ClampSpeed scales by max / w after
/// the product, the principal axes of scene 1 come from a Jacobi diagonalization): the measured largest deviation
/// is printed by the test.
const TOL: f64 = 1e-11;

fn smc(kn: f64, kt: f64, gn: f64, gt: f64) -> SmcMaterial {
    SmcMaterial {
        kn,
        kt,
        gn,
        gt,
        ..SmcMaterial::default()
    }
}

fn world() -> System {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    assert!(world.set_smc(Some(Smc::default())));
    assert!(world.set_smc_force_law(Some(PhysicalSmcLaw::Hooke)));
    world.mesh_contact_mode = MeshContactMode::Auto;
    let mut floor = Body::cuboid(1., Vec3::new(0., 0., -0.5), Vec3::new(4., 4., 1.)).unwrap();
    floor.fixed = true;
    floor.smc_material = smc(3e4, 1.2e4, 30., 12.);
    floor.material = Material {
        friction: Some(0.5),
        ..Material::default()
    };
    floor.collision_envelope = 0.01;
    assert!(floor.set_safe_margin(0.));
    world.add_body(floor);
    world
}

/// `Cloud(collide)` of the generator: mass 0.2 kg, inertia 2e-3 kg m², a sphere of radius 0.1 m.
fn cloud(world: &mut System, collide: bool) -> ParticleCloud {
    let mut template = Body::new(1., Vec3::ZERO).unwrap();
    template.radius = RADIUS;
    template.collision_envelope = 0.01;
    template.smc_material = smc(1e4, 8e3, 10., 8.);
    template.material = Material {
        friction: Some(0.4),
        ..Material::default()
    };
    let mut cloud = ParticleCloud::new(&template).unwrap();
    cloud.set_mass(world, 0.2).unwrap();
    cloud
        .set_inertia_xx(world, Vec3::new(2e-3, 2e-3, 2e-3))
        .unwrap();
    cloud.enable_collision(world, collide).unwrap();
    cloud
}

/// `Set(p, x, v, w)` of the generator: pose with a unit rotation and speeds in world axes.
fn set(world: &mut System, cloud: &ParticleCloud, n: usize, x: Vec3, v: Vec3, w: Vec3) {
    let body = world.body_mut(cloud.particle(n).unwrap()).unwrap();
    body.set_reference_to_world(Frame::new(x, Quat::IDENTITY))
        .unwrap();
    body.velocity = v;
    body.angular_velocity = w;
}

fn rows(scene: usize) -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == scene as f64)
        .collect()
}

/// Position, rotation, velocity and angular velocity of every particle of the clouds, in table order.
fn states(world: &System, clouds: &[ParticleCloud]) -> Vec<[f64; 13]> {
    let mut out = Vec::new();
    for cloud in clouds {
        for n in 0..cloud.num_particles() {
            let f = cloud.particle_frame(world, n).unwrap();
            let v = cloud.particle_vel(world, n).unwrap();
            let w = cloud.particle_angular_velocity(world, n).unwrap();
            let q = f.rotation;
            out.push([
                f.position.x,
                f.position.y,
                f.position.z,
                q.w,
                q.x,
                q.y,
                q.z,
                v.x,
                v.y,
                v.z,
                w.x,
                w.y,
                w.z,
            ]);
        }
    }
    out
}

fn compare(actual: &[[f64; 13]], expected: &[&Vec<f64>], what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let mut worst = 0f64;
    for (a, e) in actual.iter().zip(expected) {
        let mut a = *a;
        // q and -q are one rotation: compare with the sign of the reference.
        if a[3..7]
            .iter()
            .zip(&e[6..10])
            .map(|(x, y)| x * y)
            .sum::<f64>()
            < 0.
        {
            a[3..7].iter_mut().for_each(|x| *x = -*x);
        }
        for (x, y) in a.iter().zip(&e[3..]) {
            let error = (x - y).abs() / y.abs().max(1.);
            assert!(error < TOL, "{what}: {x} against {y}");
            worst = worst.max(error);
        }
    }
    worst
}

/// The scene of the generator, with the rows of step -2 checked for scene 3.
fn scene(id: usize, table: &[Vec<f64>]) -> (System, Vec<ParticleCloud>) {
    let mut world = world();
    let zero = Vec3::ZERO;
    let mut clouds = Vec::new();
    match id {
        0 | 3 => {
            let mut c = cloud(&mut world, true);
            if id == 0 {
                for _ in 0..3 {
                    c.add_particle(&mut world, Frame::IDENTITY).unwrap();
                }
                set(
                    &mut world,
                    &c,
                    0,
                    Vec3::new(0., 0., 0.15),
                    Vec3::new(0.2, 0., -0.5),
                    Vec3::new(3., 1., 0.),
                );
                set(
                    &mut world,
                    &c,
                    1,
                    Vec3::new(1., 0., RADIUS - 1e-3),
                    Vec3::new(1., 0., 0.),
                    zero,
                );
                set(
                    &mut world,
                    &c,
                    2,
                    Vec3::new(1.3, 0.001, RADIUS - 1e-3),
                    Vec3::new(-1., 0., 0.),
                    zero,
                );
            } else {
                c.add_particle(
                    &mut world,
                    Frame::new(
                        Vec3::new(0.3, 0.2, 0.5),
                        Quat::from_axis_angle(Vec3::X, 0.4),
                    ),
                )
                .unwrap();
                world.body_mut(c.particle(0).unwrap()).unwrap().velocity = Vec3::new(1., 2., 3.);
                c.resize(&mut world, 3).unwrap();
                let reset: Vec<&Vec<f64>> = table.iter().filter(|r| r[1] == -2.).collect();
                compare(&states(&world, std::slice::from_ref(&c)), &reset, "resize");
                c.set_particle_positions(
                    &mut world,
                    &[
                        0.,
                        0.,
                        0.15,
                        1.,
                        0.,
                        RADIUS - 1e-3,
                        1.3,
                        0.001,
                        RADIUS - 1e-3,
                    ],
                )
                .unwrap();
                let p = |n| c.particle_pos(&world, n).unwrap();
                let (p0, p1, p2) = (p(0), p(1), p(2));
                set(
                    &mut world,
                    &c,
                    0,
                    p0,
                    Vec3::new(0.2, 0., -0.5),
                    Vec3::new(3., 1., 0.),
                );
                set(&mut world, &c, 1, p1, Vec3::new(1., 0., 0.), zero);
                set(&mut world, &c, 2, p2, Vec3::new(-1., 0., 0.), zero);
            }
            clouds.push(c);
        }
        1 => {
            let mut c = cloud(&mut world, true);
            c.set_inertia_xx(&mut world, Vec3::new(2e-3, 3e-3, 4e-3))
                .unwrap();
            c.set_inertia_xy(&mut world, Vec3::new(4e-4, -2e-4, 3e-4))
                .unwrap();
            c.set_limit_speed(&mut world, true).unwrap();
            c.set_max_lin_vel(&mut world, 1.5).unwrap();
            c.set_max_ang_vel(&mut world, 6.).unwrap();
            c.add_particle(&mut world, Frame::IDENTITY).unwrap();
            c.add_particle(&mut world, Frame::IDENTITY).unwrap();
            set(
                &mut world,
                &c,
                0,
                Vec3::new(0., 0., 3.),
                Vec3::new(0.5, 0., 0.),
                Vec3::new(4., -2., 6.),
            );
            set(
                &mut world,
                &c,
                1,
                Vec3::new(1., 0., 3.),
                Vec3::new(0., 0.3, 0.),
                Vec3::new(-1., 5., 2.),
            );
            c.set_user_load(
                &mut world,
                0,
                Vec3::new(0.3, -0.2, 2.5),
                Vec3::new(0.01, 0.02, -0.03),
            )
            .unwrap();
            clouds.push(c);
        }
        _ => {
            let mut fixed = cloud(&mut world, true);
            fixed.set_fixed(&mut world, true).unwrap();
            fixed.add_particle(&mut world, Frame::IDENTITY).unwrap();
            set(
                &mut world,
                &fixed,
                0,
                Vec3::new(0., 0., RADIUS + 0.05),
                Vec3::new(0.4, 0., 0.),
                Vec3::new(0., 2., 0.),
            );
            let mut loose = cloud(&mut world, false);
            loose.add_particle(&mut world, Frame::IDENTITY).unwrap();
            set(
                &mut world,
                &loose,
                0,
                Vec3::new(1., 0., RADIUS + 1e-3),
                zero,
                zero,
            );
            clouds.push(fixed);
            clouds.push(loose);
        }
    }
    (world, clouds)
}

fn replay(id: usize) -> f64 {
    let table = rows(id);
    let (mut world, mut clouds) = scene(id, &table);
    let mut worst = 0f64;
    for step in 0..STEPS {
        if id == 3 && step == 150 {
            clouds[0].force_to_rest(&mut world).unwrap();
        }
        if id == 3 && step == 200 {
            clouds[0].set_mass(&mut world, 0.3).unwrap();
            clouds[0]
                .set_inertia_xx(&mut world, Vec3::new(3e-3, 3e-3, 3e-3))
                .unwrap();
        }
        world.step(DT).unwrap();
        let expected: Vec<&Vec<f64>> = table.iter().filter(|r| r[1] == step as f64).collect();
        worst = worst.max(compare(
            &states(&world, &clouds),
            &expected,
            &format!("scene {id} step {step}"),
        ));
    }
    let info: Vec<&Vec<f64>> = table.iter().filter(|r| r[1] == -1.).collect();
    assert_eq!(info.len(), clouds.len());
    for (cloud, row) in clouds.iter().zip(info) {
        let (xx, xy) = (cloud.inertia_xx(), cloud.inertia_xy());
        let actual = [
            cloud.num_particles() as f64,
            cloud.num_coords_pos_level() as f64,
            cloud.num_coords_vel_level() as f64,
            f64::from(u8::from(cloud.is_active())),
            f64::from(u8::from(cloud.is_collision_enabled())),
            cloud.mass(),
            xx.x,
            xx.y,
            xx.z,
            xy.x,
            xy.y,
            xy.z,
            f64::from(cloud.max_lin_vel()),
            f64::from(cloud.max_ang_vel()),
            f64::from(cloud.sleep_time()),
            f64::from(cloud.sleep_min_lin_vel()),
            f64::from(cloud.sleep_min_ang_vel()),
        ];
        assert_eq!(&actual[..], &row[2..], "scene {id} getters");
    }
    worst
}

#[test]
fn particle_cloud_steps_match_the_compiled_cloud() {
    let worst: Vec<f64> = (0..4).map(replay).collect();
    println!("largest relative deviation per scene: {worst:?}");
}

/// Snapshot of every body of the system, compared with `{:?}`.
fn snapshot(world: &System) -> String {
    format!(
        "{:?}",
        world
            .bodies()
            .iter()
            .map(|b| (
                b.position,
                b.orientation,
                b.velocity,
                b.angular_velocity,
                b.mass(),
                b.inertia,
                b.fixed,
                b.collide
            ))
            .collect::<Vec<_>>()
    )
}

#[test]
fn particle_cloud_rejections_leave_the_cloud_and_the_system_unchanged() {
    let mut world = world();
    let mut c = cloud(&mut world, true);
    c.add_particle(
        &mut world,
        Frame::new(Vec3::new(0., 0., 1.), Quat::IDENTITY),
    )
    .unwrap();
    c.set_user_load(&mut world, 0, Vec3::new(1., 0., 0.), Vec3::ZERO)
        .unwrap();
    let before = (snapshot(&world), format!("{c:?}"));
    let nan = f64::NAN;
    assert!(c
        .add_particle(
            &mut world,
            Frame::new(Vec3::new(nan, 0., 0.), Quat::IDENTITY)
        )
        .is_err());
    assert!(c.resize(&mut world, MAX_PARTICLES + 1).is_err());
    assert!(c.set_particle_positions(&mut world, &[0., 1.]).is_err());
    assert!(c
        .set_particle_positions(&mut world, &[0., nan, 1.])
        .is_err());
    assert!(c
        .set_particle_positions_f32(&mut world, &[0., f32::INFINITY, 1.])
        .is_err());
    assert!(c
        .set_user_load(&mut world, 0, Vec3::new(nan, 0., 0.), Vec3::ZERO)
        .is_err());
    assert!(c
        .set_user_load(&mut world, 1, Vec3::ZERO, Vec3::ZERO)
        .is_err());
    assert!(c.set_mass(&mut world, 0.).is_err());
    assert!(c.set_mass(&mut world, -1.).is_err());
    assert!(c
        .set_inertia_xx(&mut world, Vec3::new(1e-3, -1e-3, 1e-3))
        .is_err());
    assert!(c.set_inertia_xy(&mut world, Vec3::new(1., 0., 0.)).is_err());
    assert!(c
        .set_inertia(
            &mut world,
            [[1e-3, 1e-4, 0.], [0., 1e-3, 0.], [0., 0., 1e-3]]
        )
        .is_err());
    assert!(c.set_max_lin_vel(&mut world, -1.).is_err());
    assert!(c.set_max_ang_vel(&mut world, f32::NAN).is_err());
    let mut bad = Body::new(1., Vec3::ZERO).unwrap();
    bad.radius = -1.;
    assert!(ParticleCloud::new(&bad).is_err());
    assert!(c.set_template(&mut world, &bad).is_err());
    assert_eq!(before, (snapshot(&world), format!("{c:?}")));
    // A system without the bodies of the cloud is refused, and so is one whose bodies are other objects.
    let mut other = self::world();
    assert!(c.force_to_rest(&mut other).is_err());
    other.add_body(Body::new(1., Vec3::ZERO).unwrap());
    assert!(c.set_fixed(&mut other, true).is_err());
    assert!(c.particle_frame(&other, 0).is_none());
    assert!(c.particle_vel(&world, 1).is_none());
}

#[test]
fn particle_cloud_resize_resets_parks_and_reuses_bodies() {
    let mut world = world();
    let mut c = cloud(&mut world, true);
    for k in 0..4 {
        c.add_particle(
            &mut world,
            Frame::new(
                Vec3::new(k as f64, 0., 1.),
                Quat::from_axis_angle(Vec3::Z, 0.3),
            ),
        )
        .unwrap();
    }
    c.set_user_load(&mut world, 3, Vec3::new(0., 0., 5.), Vec3::new(0., 0., 1.))
        .unwrap();
    let bodies = world.bodies().len();
    let ids = c.particles();
    c.resize(&mut world, 2).unwrap();
    assert_eq!(
        (
            c.num_particles(),
            c.num_coords_pos_level(),
            c.num_coords_vel_level()
        ),
        (2, 14, 12)
    );
    assert_eq!(c.particles(), ids[..2]);
    for n in 0..2 {
        assert_eq!(c.particle_frame(&world, n).unwrap(), Frame::IDENTITY);
        assert_eq!(c.particle_vel(&world, n).unwrap(), Vec3::ZERO);
    }
    for &id in &ids[2..] {
        let b = world.body(id).unwrap();
        assert!(b.fixed && !b.collide);
    }
    // Growing takes the parked bodies back before adding new ones, with an empty user load.
    c.resize(&mut world, 5).unwrap();
    assert_eq!(world.bodies().len(), bodies + 1);
    assert_eq!(c.user_load(3), Some((Vec3::ZERO, Vec3::ZERO)));
    let parked = world.body(c.particle(3).unwrap()).unwrap();
    assert!(!parked.fixed && parked.collide);
    assert_eq!(parked.accumulator(0).unwrap().force, Vec3::ZERO);
    // A parked body taken again by add_particle starts at its pose.
    c.resize(&mut world, 1).unwrap();
    let n = c
        .add_particle(
            &mut world,
            Frame::new(Vec3::new(2., 0., 1.), Quat::IDENTITY),
        )
        .unwrap();
    assert_eq!(c.particle_pos(&world, n), Some(Vec3::new(2., 0., 1.)));
    assert_eq!(world.bodies().len(), bodies + 1);
    // Positions in single precision are promoted; a shorter list moves the first particles only.
    c.set_particle_positions_f32(&mut world, &[0.5, 0.25, 0.125])
        .unwrap();
    assert_eq!(c.particle_pos(&world, 0), Some(Vec3::new(0.5, 0.25, 0.125)));
    assert_eq!(c.particle_pos(&world, 1), Some(Vec3::new(2., 0., 1.)));
}

#[test]
fn particle_cloud_fixed_particle_in_contact_pushes_the_other_object_only() {
    // The C++ loads this contact force in the state slot of another item (ChParticle::IsContactActive is true for
    // a fixed cloud): here the fixed particle stays, with its stored speeds, and the free sphere below it is pushed.
    let mut world = world();
    let mut fixed = cloud(&mut world, true);
    fixed.set_fixed(&mut world, true).unwrap();
    assert!(!fixed.is_active());
    fixed
        .add_particle(
            &mut world,
            Frame::new(Vec3::new(0., 0., RADIUS - 5e-3), Quat::IDENTITY),
        )
        .unwrap();
    set(
        &mut world,
        &fixed,
        0,
        Vec3::new(0., 0., RADIUS - 5e-3),
        Vec3::new(0.4, 0., 0.),
        Vec3::new(0., 2., 0.),
    );
    let mut loose = cloud(&mut world, false);
    loose
        .add_particle(
            &mut world,
            Frame::new(Vec3::new(1., 0., RADIUS + 1e-3), Quat::IDENTITY),
        )
        .unwrap();
    for _ in 0..50 {
        world.step(DT).unwrap();
    }
    assert_eq!(
        fixed.particle_pos(&world, 0),
        Some(Vec3::new(0., 0., RADIUS - 5e-3))
    );
    assert_eq!(fixed.particle_vel(&world, 0), Some(Vec3::new(0.4, 0., 0.)));
    // Free fall only: no contact force reaches the particle without collision.
    let z = loose.particle_pos(&world, 0).unwrap().z;
    let vz = loose.particle_vel(&world, 0).unwrap().z;
    assert!((vz + 9.81 * 50. * DT).abs() < 1e-12, "{vz}");
    assert!(z < RADIUS + 1e-3);
    assert_eq!(loose.particle_angular_velocity(&world, 0), Some(Vec3::ZERO));
}

#[test]
fn particle_cloud_settings_reach_every_particle() {
    let mut world = world();
    let mut c = cloud(&mut world, false);
    assert!(!c.is_collision_enabled() && c.is_active() && !c.limit_speed());
    c.add_particle(&mut world, Frame::IDENTITY).unwrap();
    c.add_particle(
        &mut world,
        Frame::new(Vec3::new(1., 0., 2.), Quat::from_axis_angle(Vec3::Y, 0.5)),
    )
    .unwrap();
    c.enable_collision(&mut world, true).unwrap();
    c.set_limit_speed(&mut world, true).unwrap();
    c.set_max_lin_vel(&mut world, 2.).unwrap();
    c.set_max_ang_vel(&mut world, 3.).unwrap();
    c.set_sleep_time(1.5);
    c.set_sleep_min_lin_vel(0.25);
    c.set_sleep_min_ang_vel(0.5);
    assert_eq!(
        (c.sleep_time(), c.sleep_min_lin_vel(), c.sleep_min_ang_vel()),
        (1.5, 0.25, 0.5)
    );
    for id in c.particles() {
        let b = world.body(id).unwrap();
        assert!(b.collide && b.limit_speed && !b.sleep.allowed);
        assert_eq!((b.max_linear_speed, b.max_angular_speed), (2., 3.));
    }
    // An inertia tensor with products keeps the particle frame and turns the principal axes.
    let frame = c.particle_frame(&world, 1).unwrap();
    c.set_inertia(
        &mut world,
        [[2e-3, 4e-4, -2e-4], [4e-4, 3e-3, 3e-4], [-2e-4, 3e-4, 4e-3]],
    )
    .unwrap();
    assert_eq!(
        (c.inertia_xx(), c.inertia_xy()),
        (Vec3::new(2e-3, 3e-3, 4e-3), Vec3::new(4e-4, -2e-4, 3e-4))
    );
    let moved = c.particle_frame(&world, 1).unwrap();
    assert!((moved.position - frame.position).norm() < 1e-15);
    assert!(
        (moved.rotation.w - frame.rotation.w).abs() < 1e-15
            && (moved.rotation.y - frame.rotation.y).abs() < 1e-15
    );
    let b = world.body(c.particle(1).unwrap()).unwrap();
    assert!((b.inertia.x + b.inertia.y + b.inertia.z - 9e-3).abs() < 1e-15);
    // The user torque stays in particle axes across the change of principal axes.
    c.set_user_load(&mut world, 1, Vec3::ZERO, Vec3::new(0., 0., 1.))
        .unwrap();
    c.set_inertia_xy(&mut world, Vec3::ZERO).unwrap();
    let b = world.body(c.particle(1).unwrap()).unwrap();
    assert_eq!(b.accumulator(0).unwrap().torque, Vec3::new(0., 0., 1.));
    // ClampSpeed and ForceToRest.
    world.body_mut(c.particle(0).unwrap()).unwrap().velocity = Vec3::new(3., 4., 0.);
    world
        .body_mut(c.particle(0).unwrap())
        .unwrap()
        .angular_velocity = Vec3::new(0., 0., 6.);
    c.clamp_speed(&mut world).unwrap();
    assert_eq!(c.particle_vel(&world, 0), Some(Vec3::new(1.2, 1.6, 0.)));
    assert_eq!(
        c.particle_angular_velocity(&world, 0),
        Some(Vec3::new(0., 0., 3.))
    );
    c.force_to_rest(&mut world).unwrap();
    assert_eq!(c.particle_vel(&world, 0), Some(Vec3::ZERO));
    assert_eq!(c.particle_angular_velocity(&world, 0), Some(Vec3::ZERO));
    // A new template reaches the particles; the colors and visibility follow the callbacks.
    let mut template = Body::new(1., Vec3::ZERO).unwrap();
    template.radius = 0.25;
    c.set_template(&mut world, &template).unwrap();
    assert!(c
        .particles()
        .iter()
        .all(|&id| world.body(id).unwrap().radius == 0.25));
    assert!(!c.use_dynamic_colors());
    assert_eq!(c.visual_color(&world, 0), [1., 1., 1.]);
    assert!(c.is_visible(&world, 1));
    let color: ColorCallback = std::sync::Arc::new(|n, cloud: &ParticleCloud, w: &System| {
        [cloud.particle_pos(w, n).unwrap().x as f32, 0., 0.]
    });
    let visibility: VisibilityCallback =
        std::sync::Arc::new(|n, _: &ParticleCloud, _: &System| n == 0);
    c.register_color_callback(Some(color));
    c.register_visibility_callback(Some(visibility));
    assert!(c.use_dynamic_colors());
    assert_eq!(c.visual_color(&world, 1), [1., 0., 0.]);
    assert!(c.is_visible(&world, 0) && !c.is_visible(&world, 1));
    c.set_fixed(&mut world, true).unwrap();
    assert!(c
        .particles()
        .iter()
        .all(|&id| world.body(id).unwrap().fixed));
}

// A cloud takes MAX_PARTICLES bodies (2^14, below 96 MiB with a step) in one resize, which checks its bodies once,
// and refuses one more.
#[test]
fn particle_cloud_holds_max_particles_bodies() {
    assert_eq!(MAX_PARTICLES, 1 << 14);
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut template = Body::new(1., Vec3::ZERO).unwrap();
    template.radius = 0.1;
    let mut c = ParticleCloud::new(&template).unwrap();
    c.resize(&mut world, MAX_PARTICLES).unwrap();
    assert_eq!(
        (c.num_particles(), c.num_bodies()),
        (MAX_PARTICLES, MAX_PARTICLES)
    );
    assert!(c.add_particle(&mut world, Frame::IDENTITY).is_err());
    c.resize(&mut world, 2).unwrap();
    assert_eq!((c.num_particles(), c.num_bodies()), (2, MAX_PARTICLES));
    assert_eq!(world.bodies().len(), MAX_PARTICLES);
}
