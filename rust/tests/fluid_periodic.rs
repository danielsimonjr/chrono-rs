//! Compare interactions across an X-periodic seam with an unbounded copy.
//! Bodies and shells stay in world space, even when their markers wrap.
use chrono_rs::{
    flex,
    fluid::{Fluid, Marker, StepLimits},
    fsi,
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
    shell::Mesh,
    shell_material::Material,
};
use std::f64::consts::PI;

const H: f64 = 0.125;
const MASS: f64 = 2.;
const RHO: f64 = 1024.;
const C: f64 = 8.;
const PERIOD: f64 = 2.;
const DT: f64 = 1. / 8192.;
const AXES: [bool; 3] = [true, false, false];

fn water(periodic: bool, alpha: f64) -> Fluid {
    let mut f = Fluid::new(H, MASS, RHO, C, 0., Vec3::ZERO).unwrap();
    assert!(f.set_artificial_viscosity(Some(alpha)));
    if periodic {
        assert!(f.set_periodic_domain(Vec3::ZERO, Vec3::new(PERIOD, 2., 2.), AXES));
    }
    f
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-9 * expected.abs().max(1.),
        "{actual} vs {expected}"
    );
}

fn check_marker_limits(actual: StepLimits, world: StepLimits) {
    // The independently constructed marker uses world coordinates. A
    // local offset reduced before addition can change the last few bits
    // of its force. In these scenes the acoustic limit selects the step.
    assert_eq!(actual.courant, world.courant);
    assert_eq!(actual.recommended, world.recommended);
    assert!((actual.acceleration / world.acceleration - 1.).abs() < 128. * f64::EPSILON);
}

fn vector(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-9 * expected.norm().max(1.),
        "{actual:?} vs {expected:?}"
    );
}

fn compare(periodic: &Fluid, continuous: &Fluid) {
    assert_eq!(periodic.time(), continuous.time());
    assert_eq!(periodic.particles().len(), continuous.particles().len());
    for (p, c) in periodic.particles().iter().zip(continuous.particles()) {
        assert!((0.0..PERIOD).contains(&p.position.x));
        let mut delta = p.position - c.position;
        delta.x -= PERIOD * (delta.x / PERIOD).round();
        vector(delta, Vec3::ZERO);
        vector(p.velocity, c.velocity);
        close(p.density, c.density);
        close(p.pressure, c.pressure);
    }
}

// At separation h, |grad W| = 3/(4 pi h^4) for the cubic spline.
// The pressure term vanishes at rest density. SphForceWCSPH.cu uses
// the pair's radial velocity with the 0.01 h^2 regularizer.
fn approaching_acceleration(speed: f64, alpha: f64) -> f64 {
    MASS * alpha * C * (speed / 1.01) / RHO * 0.75 / (PI * H.powi(4))
}

#[test]
fn approaching_and_separating_pairs_have_equal_courant_but_different_acceleration() {
    for direction in [1., -1.] {
        let mut fluid = water(true, 32.);
        for side in [-1., 1.] {
            let position = Vec3::new(3. * PERIOD + side * H / 2., 4., -3.);
            fluid
                .add_particle(position, -side * direction * Vec3::X, RHO)
                .unwrap();
        }
        assert_eq!(
            fluid.particle(0).unwrap().position,
            Vec3::new(PERIOD - H / 2., 4., -3.)
        );
        assert!(!fluid.set_periodic_domain(Vec3::ZERO, Vec3::new(4., 4., 4.), AXES));
        assert!(!fluid.set_artificial_viscosity(Some(-1.)));
        let limits = fluid.time_step_limits().unwrap();
        let courant = H / (C + 2. / 1.01);
        close(limits.courant, courant);
        let a = if direction > 0. {
            let a = approaching_acceleration(2., 32.);
            close(limits.acceleration, (H / a).sqrt());
            assert!(limits.acceleration < courant);
            a
        } else {
            assert_eq!(limits.acceleration, f64::INFINITY);
            0.
        };
        close(limits.recommended, 0.3 * courant.min(limits.acceleration));
        for midpoint in [false, true] {
            let mut reference = fluid.clone();
            let mut adaptive = fluid.clone();
            let dt = adaptive.step_adaptive(1., midpoint).unwrap();
            close(dt, limits.recommended);
            if midpoint {
                reference.step(dt).unwrap();
            } else {
                reference.step_euler(dt).unwrap();
                close(
                    reference.particle(0).unwrap().velocity.x,
                    direction - a * dt,
                );
            }
            assert_eq!(adaptive.particles(), reference.particles());
        }
        close(fluid.step_adaptive(DT, true).unwrap(), DT);
    }
}

#[test]
fn adami_ghost_limits_acceleration_but_not_courant() {
    let mut fluid = water(true, 32.);
    fluid
        .add_particle(Vec3::X * (PERIOD + H / 2.), Vec3::ZERO, RHO)
        .unwrap();
    let marker = Marker {
        position: Vec3::X * (PERIOD - H / 2.),
        velocity: Vec3::X,
        ..Marker::default()
    };
    let initial = *fluid.particle(0).unwrap();
    let free = fluid.time_step_limits().unwrap();
    assert_eq!(free.acceleration, f64::INFINITY);
    let limits = fluid.time_step_limits_with_markers(&[marker]).unwrap();
    // Adami's reflected velocity is twice the marker velocity.
    close(limits.courant, H / C);
    close(
        limits.acceleration,
        (H / approaching_acceleration(2., 32.)).sqrt(),
    );
    close(limits.recommended, 0.3 * limits.acceleration);
    assert!(limits.recommended < free.recommended);
    let invalid = Marker {
        acceleration: Vec3::new(f64::NAN, 0., 0.),
        ..marker
    };
    assert!(fluid.time_step_limits_with_markers(&[invalid]).is_err());
    assert_eq!(fluid.time(), 0.);
    assert_eq!(fluid.particle(0), Some(&initial));
    assert_eq!(
        fluid.time_step_limits().unwrap().acceleration,
        f64::INFINITY
    );
    let reaction = fluid.step_markers(DT, &[marker]).unwrap()[0];
    assert!(reaction.x < 0.);
    vector(fluid.particle(0).unwrap().velocity * MASS, -reaction * DT);
}

#[test]
fn near_cutoff_seam_pair_constrains_the_courant_step() {
    let h = 0.005;
    let mut f = Fluid::new(h, 1., 1., 1., 0., Vec3::ZERO).unwrap();
    assert!(f.set_periodic_domain(Vec3::new(-0.955, 0., 0.), Vec3::new(0.045, 1., 1.), AXES,));
    f.add_particle(0.039999999999999994 * Vec3::X, 10. * Vec3::X, 1.)
        .unwrap();
    f.add_particle(-0.9500000000000001 * Vec3::X, Vec3::ZERO, 1.)
        .unwrap();
    // The kernel gradient is almost zero here, but the closing speed
    // still contributes to the CFL condition just inside support.
    let speed = 10. * 2. / (4. + 0.01);
    close(f.time_step_limits().unwrap().courant, h / (1. + speed));
}

#[test]
fn whole_laps_preserve_particle_phase_and_midpoint_marker_motion() {
    let far = 2_f64.powi(53) * Vec3::X;
    let mut flow = water(true, 0.);
    let start = 0.5 * Vec3::X;
    flow.add_particle(start, far, RHO).unwrap();
    flow.step(1.).unwrap();
    assert_eq!(flow.particle(0).unwrap().position, start);

    let mut local = water(true, 0.2);
    local
        .add_particle(H * Vec3::X, Vec3::ZERO, RHO + 1.)
        .unwrap();
    let mut distant = local.clone();
    let wall = Marker {
        velocity: Vec3::X,
        ..Marker::default()
    };
    let image = Marker {
        position: far,
        ..wall
    };
    let forces = local.step_markers(DT, &[wall]).unwrap();
    assert!(forces[0].x < 0.);
    assert_eq!(distant.step_markers(DT, &[image]).unwrap(), forces);
    assert_eq!(local.particles(), distant.particles());
}

#[test]
fn accelerating_marker_and_particle_cross_at_midpoint() {
    let setup = |periodic| {
        let mut f = water(periodic, 0.2);
        assert!(f.set_stabilization(0.08, 0.1));
        for (x, v, rho) in [(-DT / 4., 1., RHO + 1.), (H, 0.5, RHO - 1.)] {
            f.add_particle(Vec3::new(PERIOD + x, 3., 0.), v * Vec3::X, rho)
                .unwrap();
        }
        f
    };
    let (mut p, mut c) = (setup(true), setup(false));
    let marker = Marker {
        position: Vec3::new(PERIOD - DT / 2., 3. - H, 0.),
        velocity: Vec3::X * 2. + Vec3::Y,
        acceleration: Vec3::X - Vec3::Y * 2.,
    };
    for _ in 0..5 {
        let t = c.time();
        let world = Marker {
            position: marker.position + marker.velocity * t + marker.acceleration * (0.5 * t * t),
            velocity: marker.velocity + marker.acceleration * t,
            ..marker
        };
        // Pass the marker several cells away in the periodic copy.
        let image = Marker {
            position: world.position - 3. * PERIOD * Vec3::X,
            ..world
        };
        let lp = p.time_step_limits_with_markers(&[image]).unwrap();
        let lc = c.time_step_limits_with_markers(&[world]).unwrap();
        close(lp.courant, lc.courant);
        close(lp.acceleration, lc.acceleration);
        let fp = p.step_markers(DT, &[image]).unwrap()[0];
        let fc = c.step_markers(DT, &[world]).unwrap()[0];
        assert!(fc.norm() > 0.);
        vector(fp, fc);
        compare(&p, &c);
    }
    assert!(p.particle(0).unwrap().position.x < H);
}

fn coupled_fluid(periodic: bool, marker: Marker) -> Fluid {
    let mut f = water(periodic, 0.25);
    f.add_particle(
        marker.position + H * Vec3::X,
        marker.velocity - Vec3::X,
        RHO,
    )
    .unwrap();
    let limits = f.time_step_limits_with_markers(&[marker]).unwrap();
    close(
        limits.acceleration,
        (H / approaching_acceleration(2., 0.25)).sqrt(),
    );
    assert!(DT < limits.recommended);

    // At rest pressure the artificial viscosity is the only initial load.
    let mut inviscid = f.clone();
    assert!(inviscid.set_artificial_viscosity(None));
    assert_eq!(
        inviscid
            .time_step_limits_with_markers(&[marker])
            .unwrap()
            .acceleration,
        f64::INFINITY
    );
    f
}

#[test]
fn rigid_retry_preserves_periodic_impulse_and_world_moment_arm() {
    let arm = 0.25 * Vec3::Y;
    let center = (PERIOD - DT / 2.) * Vec3::X;
    let marker = Marker {
        position: center + arm,
        velocity: Vec3::X,
        ..Marker::default()
    };
    let setup = |periodic| {
        let mut world = System::default();
        let mut body = Body::new(4., center).unwrap();
        body.velocity = marker.velocity;
        world.add_body(body);
        let mut coupling = fsi::Coupling::default();
        coupling.attach(&world, 0, &[arm]).unwrap();
        (coupled_fluid(periodic, marker), world, coupling)
    };
    let (mut p, mut body, mut bridge) = setup(true);
    let (mut reference, mut world, mut control) = setup(false);
    let mut acceleration = Vec3::ZERO;
    let mut angular_acceleration = Vec3::ZERO;
    for i in 0..8 {
        if i == 1 {
            // Reject the rigid projection after the fluid stage succeeded.
            let before = *p.particle(0).unwrap();
            let load = bridge.load(0).unwrap();
            let velocity = body.body(0).unwrap().velocity;
            assert!(body.body(0).unwrap().position.x > PERIOD);
            body.joints.push(Joint::Guide {
                body: 99,
                origin: Vec3::ZERO,
                axis: Vec3::Y,
            });
            assert!(matches!(
                bridge.step_adaptive(&mut p, &mut body, DT),
                Err(fsi::Error::Rigid(_))
            ));
            body.joints.clear();
            assert_eq!(p.particle(0), Some(&before));
            assert_eq!(bridge.load(0).unwrap().force, load.force);
            assert_eq!(bridge.load(0).unwrap().torque, load.torque);
            assert_eq!(body.body(0).unwrap().velocity, velocity);
            assert_eq!(p.time(), world.time());
            assert_eq!(body.time(), world.time());
        }
        let b = body.body(0).unwrap();
        let lever = b.orientation.normalized().rotate(arm);
        let (v, w) = (b.velocity, b.angular_velocity);
        let current = Marker {
            position: b.position + lever,
            velocity: v + w.cross(lever),
            acceleration: acceleration
                + angular_acceleration.cross(lever)
                + w.cross(w.cross(lever)),
        };
        let limits = p.time_step_limits_with_markers(&[current]).unwrap();
        check_marker_limits(
            bridge.fluid_time_step_limits(&mut p, &body).unwrap(),
            limits,
        );
        let cap = if i == 7 { 1. } else { DT };
        let accepted = bridge.step_adaptive(&mut p, &mut body, cap).unwrap();
        assert_eq!(accepted, cap.min(limits.recommended));
        control.step(&mut reference, &mut world, accepted).unwrap();
        let b = body.body(0).unwrap();
        acceleration = (b.velocity - v) / accepted;
        angular_acceleration = (b.angular_velocity - w) / accepted;
        assert_eq!(body.time(), p.time());
        let load = bridge.load(0).unwrap();
        if i == 0 {
            assert!(load.force.x < 0. && load.torque.z > 0.);
        }
        vector(load.torque, lever.cross(load.force));
        vector(load.force, control.load(0).unwrap().force);
        vector(load.torque, control.load(0).unwrap().torque);
        vector(
            body.body(0).unwrap().angular_velocity,
            world.body(0).unwrap().angular_velocity,
        );
        vector(
            p.particle(0).unwrap().velocity * MASS + body.body(0).unwrap().velocity * 4.,
            4. * Vec3::X,
        );
        compare(&p, &reference);
    }
}

#[test]
fn shell_load_tracks_barycentric_marker_across_seam() {
    let weights = [0.5, 0.25, 0.25];
    let base = (PERIOD - H / 2.) * Vec3::X;
    let marker = Marker {
        position: base + Vec3::new(0., 0.25, 0.25),
        ..Marker::default()
    };
    let setup = |periodic| {
        let mut mesh = Mesh::default();
        for point in [base, base + Vec3::Y, base + Vec3::Z] {
            mesh.add_node(point, false).unwrap();
        }
        mesh.add_triangle([0, 1, 2], Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
        let mut coupling = flex::Coupling::default();
        coupling.attach(&mesh, 0, weights).unwrap();
        (coupled_fluid(periodic, marker), mesh, coupling)
    };
    let (mut p, mut shell, mut coupling) = setup(true);
    let (mut c, mut mesh, mut control) = setup(false);
    let mut acceleration = Vec3::ZERO;
    for step in 0..8 {
        let mut current = Marker {
            acceleration,
            ..Marker::default()
        };
        for (i, weight) in weights.into_iter().enumerate() {
            let node = shell.node(i).unwrap();
            current.position += weight * node.position;
            current.velocity += weight * node.velocity;
        }
        let limits = p.time_step_limits_with_markers(&[current]).unwrap();
        check_marker_limits(
            coupling.fluid_time_step_limits(&mut p, &shell).unwrap(),
            limits,
        );
        if step == 2 {
            // An unattached massless node makes the shell reject the update.
            let mut invalid = shell.clone();
            invalid.add_node(Vec3::ZERO, false).unwrap();
            let before = (
                *p.particle(0).unwrap(),
                p.time(),
                coupling.force(0),
                coupling.load(0),
            );
            assert!(matches!(
                coupling.step_adaptive(&mut p, &mut invalid, DT),
                Err(flex::Error::Shell(_))
            ));
            assert_eq!(
                before,
                (
                    *p.particle(0).unwrap(),
                    p.time(),
                    coupling.force(0),
                    coupling.load(0)
                )
            );
            assert_eq!(invalid.time(), shell.time());
        }
        let cap = if step == 7 { 1. } else { DT };
        let accepted = coupling.step_adaptive(&mut p, &mut shell, cap).unwrap();
        assert_eq!(accepted, cap.min(limits.recommended));
        control.step(&mut c, &mut mesh, accepted).unwrap();
        assert_eq!(shell.time(), p.time());
        let mut velocity = Vec3::ZERO;
        for (i, weight) in weights.into_iter().enumerate() {
            velocity += weight * shell.node(i).unwrap().velocity;
        }
        acceleration = (velocity - current.velocity) / accepted;
        let force = coupling.force(0).unwrap();
        assert!(force.x < 0.);
        vector(force, control.force(0).unwrap());
        let mut momentum = p.particle(0).unwrap().velocity * MASS;
        for (i, weight) in weights.into_iter().enumerate() {
            vector(coupling.load(i).unwrap(), weight * force);
            let node = shell.node(i).unwrap();
            vector(node.velocity, mesh.node(i).unwrap().velocity);
            momentum += node.velocity * node.mass;
        }
        vector(momentum, -MASS * Vec3::X);
        compare(&p, &c);
    }
}

#[test]
fn marker_acceleration_controls_both_adaptive_couplings() {
    let point = (PERIOD - H / 2.) * Vec3::X;
    let mut fluid = water(true, 32.);
    fluid
        .add_particle(point + H * Vec3::X, -Vec3::X, RHO)
        .unwrap();
    let mut reference = fluid.clone();
    let mut other = fluid.clone();
    let markers = [Marker {
        position: point,
        ..Marker::default()
    }];
    let cap = reference.time_step_limits().unwrap().recommended;
    let dt = reference
        .time_step_limits_with_markers(&markers)
        .unwrap()
        .recommended;
    assert!(dt < cap);
    let force = reference.step_markers(dt, &markers).unwrap()[0];

    let mut system = System::default();
    system.add_body(Body::new(4., point).unwrap());
    let mut rigid = fsi::Coupling::default();
    rigid.attach(&system, 0, &[Vec3::ZERO]).unwrap();
    assert_eq!(
        rigid.step_adaptive(&mut fluid, &mut system, cap).unwrap(),
        dt
    );
    assert_eq!(fluid.particles(), reference.particles());
    assert_eq!(rigid.load(0).unwrap().force, force);

    let mut shell = Mesh::default();
    for p in [point, point + Vec3::Y, point + Vec3::Z] {
        shell.add_node(p, false).unwrap();
    }
    shell
        .add_triangle([0, 1, 2], Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
    let mut flexible = flex::Coupling::default();
    flexible.attach(&shell, 0, [1., 0., 0.]).unwrap();
    assert_eq!(
        flexible.step_adaptive(&mut other, &mut shell, cap).unwrap(),
        dt
    );
    assert_eq!(other.particles(), reference.particles());
    assert_eq!(flexible.force(0), Some(force));
}
