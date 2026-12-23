//! Updated particle neighborhoods and force balance in ChMatterPeriLiquid.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Liquid, Node, System},
};
use std::f64::consts::PI;

const LAW: Liquid = Liquid {
    compiled_quirks: false,
    density: 2.,
    viscosity: 0.75,
    pressure_stiffness: 4.,
};

fn node(position: Vec3, velocity: Vec3, volume: f64) -> Node {
    Node {
        position,
        velocity,
        volume,
        fixed: false,
        boundary: false,
    }
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-11, "{a} vs {b}");
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-11, "{a:?} vs {b:?}");
}

#[test]
fn analytical_pair_uses_neighbor_mass_and_current_sph_volume() {
    let axis = Vec3::new(0.6, 0.8, 0.);
    let va = Vec3::X;
    let vb = Vec3::new(-1., 1., 2.);
    let nodes = vec![node(Vec3::ZERO, va, 2.), node(0.5 * axis, vb, 4.)];
    let mut model = System::new_liquid(nodes, LAW, 2., Vec3::ZERO).unwrap();
    assert!(model.bonds().is_empty());
    // For h=2, W(0) = 315/(64*pi*h^3) and W(1/2)/W(0) = (15/16)^3.
    let w0 = 315. / (512. * PI);
    let w = w0 * (15_f64 / 16.).powi(3);
    let density = [4. * w0 + 8. * w, 8. * w0 + 4. * w];
    let pressure = density.map(|rho| 4. * (rho - 2.));
    let volume = [4. / density[0], 8. / density[1]];
    let response = model.response();
    assert_eq!(response.liquid.len(), 2);
    for (i, state) in response.liquid.iter().enumerate() {
        close(state.density, density[i]);
        close(state.pressure, pressure[i]);
        close(state.volume, volume[i]);
    }
    let average = 0.5 * (pressure[0] + pressure[1]);
    let scale = volume[0] * volume[1] * 45. / (64. * PI) * 1.5;
    let force = scale * (0.75 * (vb - va) - 1.5 * average * axis);
    near(response.forces[0], force);
    near(response.forces[1], -force);
    let dt = 0.01;
    assert_eq!(model.step(dt, &[]), Ok(0));
    let [a, b] = model.nodes() else {
        panic!("expected two particles")
    };
    near(a.velocity, va + dt * force / 4.);
    near(b.velocity, vb - dt * force / 8.);
    near(4. * a.velocity + 8. * b.velocity, 4. * va + 8. * vb);
    near(a.position, dt * a.velocity);
    near(b.position, 0.5 * axis + dt * b.velocity);
}

#[test]
fn particles_enter_and_leave_support_without_creating_bonds() {
    let nodes = vec![
        node(Vec3::ZERO, Vec3::ZERO, 1.),
        node(1.25 * Vec3::X, -2. * Vec3::X, 1.),
    ];
    let mut model = System::new_liquid(nodes, LAW, 1., Vec3::ZERO).unwrap();
    let isolated = 2. * 315. / (64. * PI);
    let dt = 0.125;
    // At exactly h the kernel and both pair forces vanish.
    for _ in 0..2 {
        close(model.response().liquid[0].density, isolated);
        assert_eq!(model.response().forces, [Vec3::ZERO; 2]);
        model.step(dt, &[]).unwrap();
    }
    assert!(model.bonds().is_empty());
    let rho = isolated * (1. + (7_f64 / 16.).powi(3));
    close(model.response().liquid[1].density, rho);
    let f = model.response().forces[0];
    assert!(f.x < 0.);
    // Cancel the pair force and reverse the second particle to exit support.
    model.step(dt, &[-f, f + 64. * Vec3::X]).unwrap();
    near(model.nodes()[1].velocity, 2. * Vec3::X);
    close(model.response().liquid[1].density, isolated);
    assert_eq!(model.response().forces, [Vec3::ZERO; 2]);
    assert!(model.bonds().is_empty());
}

#[test]
fn irregular_cloud_preserves_total_momentum_under_viscosity() {
    let nodes = vec![
        node(Vec3::ZERO, Vec3::X, 0.4),
        node(0.5 * Vec3::Y, -Vec3::Y, 0.5),
        node(0.4 * Vec3::X, Vec3::Z, 0.75),
        node(-0.8 * Vec3::Z, Vec3::ZERO, 0.6),
    ];
    let mut model = System::new_liquid(nodes, LAW, 1., Vec3::ZERO).unwrap();
    let initial = Vec3::new(0.8, -1., 1.5);
    for _ in 0..20 {
        model.step(0.001, &[]).unwrap();
        let momentum = model
            .nodes()
            .iter()
            .zip([0.8, 1., 1.5, 1.2])
            .fold(Vec3::ZERO, |acc, (n, m)| acc + m * n.velocity);
        near(momentum, initial);
    }
}

#[test]
fn coincident_particles_reject_the_step_and_retain_the_previous_response() {
    let first = node(Vec3::ZERO, Vec3::ZERO, 1.);
    let second = node(2. * Vec3::X, -4. * Vec3::X, 1.);
    assert!(System::new_liquid(vec![first, first], LAW, 1., Vec3::ZERO).is_err());
    let mut model = System::new_liquid(vec![first, second], LAW, 1., Vec3::ZERO).unwrap();
    let before = model.clone();
    assert!(model.step(0.5, &[]).is_err());
    assert_eq!(model, before);
    assert_eq!(model.step(0.375, &[]), Ok(0));
    assert!(model.response().liquid[0].density > before.response().liquid[0].density);
}

#[test]
fn coefficients_allow_zero_but_reject_negative_or_nonfinite_values() {
    let nodes = vec![
        node(Vec3::ZERO, Vec3::X, 1.),
        node(0.5 * Vec3::Y, Vec3::ZERO, 1.),
    ];
    for law in [
        Liquid { density: 0., ..LAW },
        Liquid {
            density: f64::NAN,
            ..LAW
        },
        Liquid {
            viscosity: -1.,
            ..LAW
        },
        Liquid {
            viscosity: f64::NAN,
            ..LAW
        },
        Liquid {
            pressure_stiffness: -1.,
            ..LAW
        },
        Liquid {
            pressure_stiffness: f64::INFINITY,
            ..LAW
        },
    ] {
        assert!(System::new_liquid(nodes.clone(), law, 1., Vec3::ZERO).is_err());
    }
    let law = Liquid {
        pressure_stiffness: 0.,
        viscosity: 0.,
        ..LAW
    };
    let model = System::new_liquid(nodes, law, 1., Vec3::ZERO).unwrap();
    assert_eq!(model.response().forces, [Vec3::ZERO; 2]);
}

#[test]
fn compiled_quirks_reverse_the_viscous_force_and_drop_the_self_density() {
    // Two equal particles at rest separation 0.5 with opposite velocities
    // along x, no pressure. Poly6 and spiky kernels with h = 1.
    let nodes = vec![
        node(Vec3::ZERO, Vec3::X, 0.125),
        node(Vec3::X * 0.5, -Vec3::X, 0.125),
        node(Vec3::new(5., 5., 5.), Vec3::ZERO, 0.125),
    ];
    let law = Liquid {
        pressure_stiffness: 0.,
        viscosity: 0.75,
        ..LAW
    };
    let documented = System::new_liquid(nodes.clone(), law, 1., Vec3::ZERO).unwrap();
    let compiled = System::new_liquid(
        nodes,
        Liquid {
            compiled_quirks: true,
            ..law
        },
        1.,
        Vec3::ZERO,
    )
    .unwrap();
    // Documented: the approaching pair decelerates.
    assert!(documented.response().forces[0].x < 0.);
    // Compiled: density m W(0.5) with m = 0.25 kg, so V = 1/W, and the
    // force on node 0 is (v0 - v1) mu V W_visc, along +x.
    let (poly6, spiky) = (315. / (64. * PI), 45. / PI);
    let w = poly6 * 0.75_f64.powi(3);
    let volume = 1. / w;
    let state = compiled.response().liquid[0];
    assert!((state.density - 0.25 * w).abs() < 1e-14 * state.density);
    assert!((state.volume - volume).abs() < 1e-14 * volume);
    let expected = 2. * 0.75 * volume * spiky * 0.5;
    let force = compiled.response().forces[0];
    assert!(
        (force.x - expected).abs() < 1e-12 * expected,
        "{force:?} vs {expected}"
    );
    assert_eq!(compiled.response().forces[1], -force);
    // An isolated particle has zero density, zero volume and no force.
    assert_eq!(compiled.response().liquid[2].volume, 0.);
    assert_eq!(compiled.response().forces[2], Vec3::ZERO);
    assert!(documented.response().liquid[2].volume > 0.);
}

#[test]
fn compiled_quirks_weight_each_density_by_the_node_own_mass() {
    // Unequal volumes: the compiled density of each node uses its own mass.
    let nodes = vec![
        node(Vec3::ZERO, Vec3::ZERO, 0.1),
        node(Vec3::X * 0.5, Vec3::ZERO, 0.3),
    ];
    let law = Liquid {
        compiled_quirks: true,
        ..LAW
    };
    let model = System::new_liquid(nodes, law, 1., Vec3::ZERO).unwrap();
    let w = 315. / (64. * PI) * 0.75_f64.powi(3);
    let liquid = &model.response().liquid;
    close(liquid[0].density, 0.2 * w);
    close(liquid[1].density, 0.6 * w);
    // Both volumes are then 1 / W.
    close(liquid[0].volume, 1. / w);
    close(liquid[1].volume, 1. / w);
}

#[test]
fn compiled_viscosity_feeds_kinetic_energy_into_an_approaching_pair() {
    // Two FillBox nodes (0.5 m cells, 0.125 m³, 1000 kg/m³) approach at
    // 0.01 m/s with no pressure and no gravity. The compiled
    // ChMatterPeriLiquid (semi-implicit Euler, 1 ms steps) speeds both up:
    // 0.010009471702788831 m/s after 5 steps, 0.010075908862910618 m/s
    // after 40. The documented viscosity slows them down.
    let nodes = vec![
        node(Vec3::new(-0.25, 0., 0.), 0.01 * Vec3::X, 0.125),
        node(Vec3::new(0.25, 0., 0.), -0.01 * Vec3::X, 0.125),
    ];
    let law = Liquid {
        density: 1000.,
        viscosity: 0.5,
        pressure_stiffness: 0.,
        compiled_quirks: true,
    };
    let speed = |law: Liquid, steps: usize| {
        let mut model = System::new_liquid(nodes.clone(), law, 0.8, Vec3::ZERO).unwrap();
        for _ in 0..steps {
            model.step(0.001, &[]).unwrap();
        }
        model.nodes()[0].velocity.x
    };
    for (steps, cxx) in [(5, 0.010009471702788831), (40, 0.010075908862910618)] {
        let v = speed(law, steps);
        assert!((v - cxx).abs() < 1e-16, "{steps}: {v} vs {cxx}");
    }
    let documented = Liquid {
        compiled_quirks: false,
        ..law
    };
    assert!(speed(documented, 40) < 0.01);
}
