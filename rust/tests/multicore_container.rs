//! Replay of multicore-container.csv (src/tests/rust/multicore-container.sh):
//! the constructor values of the fields of ChParticleContainer and
//! ChFluidContainer that no step reads, `start_row` and the counts of every
//! step, and SetPos and SetPosDt on the container of a running system; then
//! the functions of the container by name, against hand-computed values.

use chrono_rs::collision::system::{ModelShape, Narrowphase, ParticleContact, ShapeInstance};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::multicore_contact::constraints::{Body, NodeInput, RigidRigid};
use chrono_rs::multicore_contact::links::{LinkLock, LockKind};
use chrono_rs::multicore_contact::particles::{
    particle_neighbors, ElasticSettings, FluidSettings, ParticleContainer, ParticleRows,
    ParticleSettings,
};
use chrono_rs::multicore_contact::settings::SolverSettings;
use chrono_rs::multicore_contact::solver::NodeRows;
use chrono_rs::multicore_contact::system::{ContainerCounts, RigidBody, SystemNsc};
use chrono_rs::multicore_contact::Mode;
use chrono_rs::physics::contact_material::ContactMaterialNsc;

const TABLE: &str = include_str!("multicore-container.csv");
/// Largest absolute difference of a state (m, m/s, rad/s) or residual.
const TOL: f64 = 1e-12;
const DT: f64 = 0.002;

fn rows() -> Vec<Vec<f64>> {
    TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn sphere_or_box(shape: ModelShape, z: f64, mu: f32) -> (ShapeInstance, ContactMaterialNsc) {
    let mut m = ContactMaterialNsc::default();
    m.friction.set_friction(mu);
    let s = ShapeInstance {
        shape,
        position: Vec3::new(0., 0., z),
        rotation: Quat::IDENTITY,
    };
    (s, m)
}

fn container(kind: usize) -> ParticleContainer {
    let settings = ParticleSettings {
        kernel_radius: 0.1,
        collision_envelope: 0.001,
        mass: if kind == 1 { 0.8 } else { 0.05 },
        contact_recovery_speed: 0.5,
        contact_mu: 0.4,
        ..ParticleSettings::default()
    };
    let mut c = if kind == 1 {
        ParticleContainer::fluid(settings, FluidSettings::default()).unwrap()
    } else {
        ParticleContainer::new(settings).unwrap()
    };
    let (mut pos, mut vel) = (Vec::new(), Vec::new());
    for n in 0..8 {
        let (i, j, k) = ((n % 2) as f64, (n / 2 % 2) as f64, (n / 4) as f64);
        pos.push(Vec3::new(0.09375 * i, 0.09375 * j, 0.0625 + 0.09375 * k));
        vel.push(Vec3::new(0.125 * i, 0., 0.0625 * j));
    }
    assert!(c.add(&pos, &vel));
    c
}

fn scene(kind: usize) -> SystemNsc {
    let mut sys = SystemNsc::with_quirks(true);
    sys.set_solver_settings(SolverSettings {
        solver_mode: Mode::Sliding,
        max_iteration_normal: 0,
        max_iteration_sliding: 30,
        max_iteration_spinning: 0,
        max_iteration_bilateral: 40,
        tolerance: 1e-4,
        ..SolverSettings::default()
    });
    let c = sys.collision_mut();
    c.set_envelope(0.005).unwrap();
    c.set_narrowphase(Narrowphase::Hybrid);
    let body = |mass, moments, position| {
        RigidBody::new(mass, moments, Vec3::ZERO, position, Quat::IDENTITY).unwrap()
    };
    let mut ground = body(1., Vec3::new(1., 1., 1.), Vec3::ZERO);
    ground.set_fixed(true);
    let half = Vec3::new(2., 2., 0.1);
    let floor = sphere_or_box(ModelShape::Box { half }, -0.1, 0.5);
    sys.add_body(ground, &[floor]).unwrap();
    let j = 0.0036;
    let mut ball = body(0.4, Vec3::new(j, j, j), Vec3::new(1., 0., 0.15));
    assert!(ball.set_velocity(Vec3::new(0.2, 0., 0.)));
    let skin = sphere_or_box(ModelShape::Sphere { radius: 0.15 }, 0., 0.2);
    sys.add_body(ball, &[skin]).unwrap();
    let mut bob = body(0.7, Vec3::new(0.01, 0.02, 0.03), Vec3::new(-1., 0., 1.));
    bob.enable_collision(false);
    sys.add_body(bob, &[]).unwrap();
    let frame = (Vec3::new(-1.5, 0., 1.), Quat::IDENTITY);
    let joint = LinkLock::initialize(LockKind::Spherical, 2, 0, frame, frame, sys.bodies());
    sys.add_link(joint.unwrap()).unwrap();
    sys.set_particles(container(kind));
    sys
}

fn state(sys: &SystemNsc) -> Vec<f64> {
    let mut out = Vec::new();
    for b in sys.bodies() {
        let (p, q) = (b.position(), b.rotation());
        let (v, w) = (b.velocity(), b.angular_velocity_local());
        out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        out.extend([v.x, v.y, v.z, w.x, w.y, w.z]);
    }
    let c = sys.particles().unwrap();
    for (p, v) in c.positions().iter().zip(c.velocities()) {
        out.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
    }
    out
}

#[test]
fn container_scenes_follow_the_compiled_steps() {
    let table = rows();
    assert_eq!(table.len(), 44);
    let (mut worst, mut steps) = (0f64, 0);
    for kind in 0..2 {
        let mut sys = scene(kind);
        for r in table.iter().filter(|r| r[0] as usize == kind && r[1] == 1.) {
            let step = r[2] as usize;
            if step == 6 {
                let p = sys.particles_mut().unwrap();
                assert!(p.set_position(5, Vec3::new(0.25, 0.125, 0.3125)));
                assert!(p.set_velocity(5, Vec3::new(0., -0.5, -1.)));
            }
            if step == 12 {
                let p = sys.particles_mut().unwrap();
                assert!(p.set_position(0, Vec3::new(-0.125, 0.0625, 0.046875)));
                assert!(p.set_velocity(0, Vec3::new(1., 0.25, 0.)));
            }
            if step > 0 {
                let report = sys.step(DT).unwrap();
                let problem = sys.last_rows().unwrap().problem();
                let counts = sys.container_counts().unwrap();
                let got = [
                    sys.particles().unwrap().start_row() as usize,
                    problem.unilaterals(),
                    problem.bilaterals(),
                    counts.rigid_contacts,
                    counts.pairs,
                    report.iterations,
                ];
                let expected: Vec<usize> = r[3..9].iter().map(|&v| v as usize).collect();
                assert_eq!(got[..], expected[..], "kind {kind} step {step}");
                let error = (report.residual - r[9]).abs();
                worst = worst.max(error);
                assert!(error <= TOL, "kind {kind} step {step} residual");
                steps += 1;
            } else {
                let c = sys.particles().unwrap();
                assert_eq!(c.start_row(), 0);
                assert_eq!(sys.container_counts(), Some(ContainerCounts::default()));
            }
            let got = state(&sys);
            assert_eq!(got.len(), r.len() - 10);
            for (i, (a, e)) in got.iter().zip(&r[10..]).enumerate() {
                worst = worst.max((a - e).abs());
                assert!((a - e).abs() <= TOL, "kind {kind} step {step} {i}: {a} {e}");
            }
        }
    }
    assert_eq!(steps, 40);
    println!("40 steps, largest error {worst:.1e}");
}

fn elastic_values(e: &ElasticSettings) -> [f64; 9] {
    [
        e.nu,
        e.youngs_modulus,
        e.hardening_coefficient,
        e.lame_lambda,
        e.lame_mu,
        e.theta_s,
        e.theta_c,
        e.alpha_flip,
        e.yield_stress,
    ]
}

#[test]
fn elastic_fields_start_as_the_constructors_set_them() {
    for r in rows().iter().filter(|r| r[1] == 0.) {
        let c = container(r[0] as usize);
        let got = elastic_values(c.elastic());
        assert_eq!(got[..8], r[2..], "kind {}", r[0]);
        // No constructor sets yield_stress.
        assert_eq!(got[8], 0.);
        assert_eq!(*c.elastic(), ElasticSettings::default());
    }
}

#[test]
fn elastic_fields_are_stored_apart_and_change_no_step() {
    for kind in 0..2 {
        let mut plain = scene(kind);
        let mut edited = scene(kind);
        let set = ElasticSettings {
            nu: 0.31,
            youngs_modulus: 2.5e6,
            hardening_coefficient: 7.,
            lame_lambda: 11.,
            lame_mu: 13.,
            theta_s: 0.017,
            theta_c: 0.019,
            alpha_flip: 0.23,
            yield_stress: 29.,
        };
        let c = edited.particles_mut().unwrap();
        assert!(c.set_elastic(set));
        let wanted = [0.31, 2.5e6, 7., 11., 13., 0.017, 0.019, 0.23, 29.];
        assert_eq!(elastic_values(c.elastic()), wanted);
        // The Lamé parameters do not follow the modulus.
        let stiffer = ElasticSettings {
            youngs_modulus: 1.,
            ..set
        };
        assert!(c.set_elastic(stiffer));
        assert_eq!((c.elastic().lame_lambda, c.elastic().lame_mu), (11., 13.));
        // One value that is not finite in any field is refused.
        let before = c.clone();
        for i in 0..9 {
            let mut bad = set;
            *[
                &mut bad.nu,
                &mut bad.youngs_modulus,
                &mut bad.hardening_coefficient,
                &mut bad.lame_lambda,
                &mut bad.lame_mu,
                &mut bad.theta_s,
                &mut bad.theta_c,
                &mut bad.alpha_flip,
                &mut bad.yield_stress,
            ][i] = f64::NAN;
            assert!(!c.set_elastic(bad), "field {i}");
        }
        assert_eq!(*c, before);
        for _ in 0..3 {
            assert!(plain.step(DT).is_some() && edited.step(DT).is_some());
        }
        assert_eq!(state(&plain), state(&edited));
        assert_eq!(*edited.particles().unwrap().elastic(), stiffer);
    }
}

#[test]
fn shear_fields_hold_one_value_per_fluid_particle() {
    let mut sys = scene(1);
    let mut plain = scene(1);
    let tensors: Vec<[[f64; 3]; 3]> = (0..8)
        .map(|i| [0., 3., 6.].map(|r| [0., 1., 2.].map(|c| 100. * i as f64 + r + c)))
        .collect();
    let traces: Vec<f64> = tensors
        .iter()
        .map(|m| m[0][0] + m[1][1] + m[2][2])
        .collect();
    let c = sys.particles_mut().unwrap();
    assert!(c.shear_tensor().is_empty() && c.shear_trace().is_empty());
    assert!(c.set_shear_tensor(&tensors) && c.set_shear_trace(&traces));
    assert_eq!(c.shear_tensor(), &tensors[..]);
    assert_eq!(c.shear_trace(), &traces[..]);
    let before = c.clone();
    assert!(!c.set_shear_tensor(&tensors[..7]) && !c.set_shear_trace(&traces[..7]));
    let mut bad = tensors.clone();
    bad[7][2][2] = f64::INFINITY;
    assert!(!c.set_shear_tensor(&bad));
    assert!(!c.set_shear_trace(&[f64::NAN; 8]));
    assert_eq!(*c, before);
    // No step reads or changes them.
    assert!(sys.step(DT).is_some() && plain.step(DT).is_some());
    assert_eq!(state(&sys), state(&plain));
    let c = sys.particles_mut().unwrap();
    assert_eq!(c.shear_tensor(), &tensors[..]);
    assert!(c.set_shear_tensor(&[]) && c.set_shear_trace(&[]));
    assert!(c.shear_tensor().is_empty() && c.shear_trace().is_empty());
    // ChParticleContainer has neither field.
    let mut p = container(0);
    assert!(!p.set_shear_tensor(&tensors) && !p.set_shear_trace(&traces));
    assert!(p.set_shear_tensor(&[]) && p.set_shear_trace(&[]));
}

#[test]
fn start_row_is_replaced_by_an_accepted_step_only() {
    let mut sys = scene(0);
    sys.particles_mut().unwrap().set_start_row(77);
    assert!(sys.step(-1.).is_none());
    // Two particles at one point refuse the step after the rows are laid out.
    let mut broken = sys.clone();
    let p = broken.particles_mut().unwrap();
    let at = p.positions()[1];
    assert!(p.set_position(0, at));
    assert!(broken.step(DT).is_none());
    assert_eq!(broken.particles().unwrap().start_row(), 77);
    assert_eq!(sys.particles().unwrap().start_row(), 77);
    assert!(sys.step(DT).is_some());
    // One contact of the ball in SLIDING, three rows of the joint.
    assert_eq!(sys.particles().unwrap().start_row(), 6);
    // An empty container follows the same rows.
    sys.set_particles(ParticleContainer::new(ParticleSettings::default()).unwrap());
    assert!(sys.step(DT).is_some());
    assert_eq!(sys.particles().unwrap().start_row(), 6);
}

#[test]
fn the_empty_virtual_functions_change_nothing() {
    for kind in 0..2 {
        let mut sys = scene(kind);
        assert!(sys.step(DT).is_some());
        let before = sys.particles().unwrap().clone();
        let c = sys.particles_mut().unwrap();
        c.compute_dof();
        c.inner_solve();
        c.update_rhs();
        assert_eq!(*c, before);
    }
}

#[test]
fn a_container_of_the_other_kind_has_zero_forces_and_counts() {
    // The rows of the last step belong to a particle container; a fluid of
    // the same size has no density rows in them, and the reverse.
    for kind in 0..2 {
        let mut sys = scene(kind);
        for _ in 0..4 {
            assert!(sys.step(DT).is_some());
        }
        sys.set_particles(container(1 - kind));
        assert_eq!(sys.container_counts(), Some(ContainerCounts::default()));
        let forces = if kind == 0 {
            sys.fluid_forces()
        } else {
            sys.pressure_forces()
        };
        assert_eq!(forces, Some(vec![Vec3::ZERO; 8]));
    }
    assert!(SystemNsc::new().container_counts().is_none());
    assert!(SystemNsc::new().particles_mut().is_none());
}

#[test]
fn container_functions_give_the_hand_computed_values() {
    // Two particles 0.08 m apart along X with a kernel radius of 0.1 m, and
    // one contact with a free unit body.
    for fluid in [false, true] {
        let settings = ParticleSettings {
            kernel_radius: 0.1,
            mass: 0.25,
            mu: 0.5,
            max_velocity: 2.,
            contact_recovery_speed: 1000.,
            ..ParticleSettings::default()
        };
        let mut c = if fluid {
            ParticleContainer::fluid(settings, FluidSettings::default()).unwrap()
        } else {
            ParticleContainer::new(settings).unwrap()
        };
        let pos = [Vec3::ZERO, Vec3::new(0.08, 0., 0.)];
        assert!(c.add(&pos, &[]));
        // Update3DOF: (h m) g.
        let g = c.gravity_impulse(Vec3::new(0., 2., -8.), 0.5);
        assert_eq!(g, [0., 0.25, -1., 0., 0.25, -1.]);
        // UpdatePosition: the speed limit, then x += h v.
        let n = particle_neighbors(&pos, &settings).unwrap();
        assert_eq!(n.order, [0, 1]);
        assert_eq!(c.sorted_velocities(&n), [0.; 6]);
        let mut moved = c.clone();
        assert!(moved.advance(&n, &[0., 0., 1., 0., 6., 8.], 0.5));
        assert_eq!(
            moved.velocities(),
            [Vec3::new(0., 0., 1.), Vec3::new(0., 1.2, 1.6)]
        );
        assert_eq!(
            moved.positions(),
            [Vec3::new(0., 0., 0.5), Vec3::new(0.08, 0.6, 0.8)]
        );
        assert!(!moved.advance(&n, &[0.; 3], 0.5));
        // PostProcess: the velocities in the order of the cells.
        let swapped = [pos[1] + Vec3::new(1., 0., 0.), pos[0]];
        let back = particle_neighbors(&swapped, &settings).unwrap();
        assert_eq!(back.order, [1, 0]);
        assert_eq!(moved.sorted_velocities(&back), [0., 1.2, 1.6, 0., 0., 1.]);

        // ParticleRows: the boundary row starts the block, then the pair
        // rows (normal, two tangents) or one density row per particle.
        let body = Body {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            active: true,
            inverse_mass: 1.,
            inverse_inertia: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        };
        let contact = ParticleContact {
            particle: 1,
            body: 0,
            normal: Vec3::new(0., 0., 1.),
            point: Vec3::ZERO,
            depth: -0.01,
        };
        let rows: ParticleRows = c
            .rows(&n, &[contact], &[body], &[(0.5, 0.)], 0, 0.1, false)
            .unwrap();
        assert_eq!(rows.density_start, 1);
        assert_eq!(rows.rows.len(), if fluid { 3 } else { 4 });
        // The body feels -u, the particle in columns 9 to 11 feels u.
        let first: Vec<_> = rows.rows[0].iter().filter(|e| e.1 != 0.).collect();
        assert_eq!(first, [&(2, -1.), &(11, 1.)]);
        assert_eq!(rows.bias[0], (1. / 0.1) * -0.01);

        // ComputeInvMass: 1 / m on the particle columns, M^-1 on the body.
        let build = |mass: f64| {
            let input = NodeInput {
                particles: 2,
                mass,
                rows: rows.clone(),
            };
            let nodes = Some(input);
            RigidRigid::with_nodes(
                Mode::Sliding,
                &[],
                &[],
                &[],
                nodes,
                &[body],
                0.1,
                0.,
                1.,
                true,
            )
        };
        let system = build(0.25).unwrap();
        let v = system.free_velocity(&[0.; 12], &[1.; 12]).unwrap();
        assert_eq!(v, [1., 1., 1., 1., 1., 1., 4., 4., 4., 4., 4., 4.]);
        assert!(build(0.).is_none());

        // Project: the boundary row is clamped at zero; a particle pair goes
        // to its cone (mu 0.5), a density row stays as it is.
        let block: &NodeRows = system.problem().nodes();
        assert_eq!(block.rows(), rows.rows.len());
        let mut gamma = vec![-1.; block.rows()];
        if !fluid {
            // Inside the polar cone, 0.5 |t| <= -n: the tip.
            gamma[2..4].copy_from_slice(&[0.3, 0.4]);
        }
        system.problem().project(Mode::Sliding, &mut gamma);
        let expected: &[f64] = if fluid { &[0., -1., -1.] } else { &[0.; 4] };
        assert_eq!(gamma, expected);
        if !fluid {
            // Inside the cone: unchanged.
            let mut inside = vec![2., 2., 0.3, 0.4];
            system.problem().project(Mode::Sliding, &mut inside);
            assert_eq!(inside, [2., 2., 0.3, 0.4]);
        }

        // PreSolve: 0.9 times the kept impulses of the density rows from
        // the row given; nothing for particles.
        if fluid {
            let mut gamma = [7., 2., 4.];
            let next = c.post_solve(&n, &mut gamma, 1, vec![0.; 2], false).unwrap();
            assert_eq!(gamma, [7., 2., 4.]);
            let mut start = [5.; 3];
            next.warm_start(&mut start, 1);
            assert_eq!(start, [5., 2. * 0.9, 4. * 0.9]);
        } else {
            let mut start = [5.; 3];
            c.warm_start(&mut start, 1);
            assert_eq!(start, [5.; 3]);
        }
    }
}

#[test]
fn a_step_with_a_container_bounds_the_entries_of_all_rows() {
    // 2^18 free rows of three entries hold MAX_ROW_ENTRIES; a bilateral row
    // beside them passes it, and one container entry less makes no room for
    // its twelve.
    use chrono_rs::multicore_contact::constraints::BilateralRow;
    use chrono_rs::multicore_contact::particles::MAX_ROW_ENTRIES;
    let body = Body {
        position: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        active: true,
        inverse_mass: 1.,
        inverse_inertia: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    };
    let count = MAX_ROW_ENTRIES / 3;
    let row = BilateralRow {
        bodies: [0, 1],
        jacobian: [[1.; 6]; 2],
        rhs: 0.,
    };
    let build = |short: usize, links: &[BilateralRow]| {
        let mut rows = vec![vec![(12, 1.), (13, 1.), (14, 1.)]; count];
        rows[..short].iter_mut().for_each(Vec::clear);
        let block = NodeRows {
            free: count,
            particles: 1,
            ..NodeRows::default()
        };
        let input = NodeInput {
            particles: 1,
            mass: 1.,
            rows: ParticleRows {
                rows,
                bias: vec![0.; count],
                compliance: vec![0.; count],
                block,
                ..ParticleRows::default()
            },
        };
        let (mode, bodies) = (Mode::Normal, [body; 2]);
        RigidRigid::with_nodes(
            mode,
            &[],
            &[],
            links,
            Some(input),
            &bodies,
            0.1,
            0.,
            1.,
            true,
        )
    };
    assert!(build(0, &[]).is_some());
    assert!(build(3, &[row]).is_none());
    assert!(build(4, &[row]).is_some());
}
