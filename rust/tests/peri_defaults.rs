//! Constructor values and scalar functions of the Chrono::Peridynamics
//! classes, from src/tests/rust/peri-defaults.sh, and the limits of the
//! linear elastic material that the C++ documents without using them.
use chrono_rs::{
    math::Vec3,
    peridynamics::{
        influence, volume_correction, Error, LinearElastic, LinearLimits, Liquid, Material, Matter,
        Node, NodeAttributes, Part, Springs, System,
    },
};
use std::f64::consts::PI;

const CSV: &str = include_str!("peri-defaults.csv");
/// Relative tolerance of moduli, which take a few roundings.
const TOL: f64 = 1e-15;

fn close(x: f64, y: f64) {
    assert!((x - y).abs() <= TOL * y.abs().max(1.), "{x} for {y}");
}

#[test]
fn defaults_moduli_and_scalar_functions_match_the_compiled_classes() {
    let mut rows = 0;
    for line in CSV.lines() {
        let r: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        rows += 1;
        let node = NodeAttributes::default();
        let brittle = Material::default();
        let linear = LinearElastic::default();
        match r[0] as usize {
            0 => {
                let flags = [
                    node.is_requiring_bonds,
                    node.is_boundary,
                    node.is_fluid,
                    node.is_colliding,
                ];
                let code: usize = (0..4).map(|k| usize::from(flags[k]) << k).sum();
                assert_eq!(
                    [
                        node.volume,
                        node.horizon,
                        node.collision_radius,
                        node.volume_size,
                        node.mass,
                        code as f64,
                    ],
                    r[1..7]
                );
                assert_eq!(f64::from(u8::from(node.is_requiring_collision())), r[7]);
            }
            1 => {
                close(brittle.bulk(), r[1]);
                assert_eq!([brittle.damping, brittle.max_stretch], r[2..4]);
            }
            // The implicit matter takes the same material with its break
            // stretch beside it.
            2 => {
                close(brittle.bulk(), r[1]);
                assert_eq!(
                    [brittle.damping, brittle.max_stretch, brittle.max_stretch],
                    r[2..5]
                );
            }
            3 => {
                let (bulk, shear) = linear.moduli().unwrap();
                let limits = LinearLimits::default();
                assert_eq!(
                    [bulk, shear, limits.bulk_damping, limits.max_stretch],
                    r[1..5]
                );
            }
            4 => {
                let l = Liquid::default();
                assert_eq!([l.viscosity, l.pressure_stiffness, l.density], r[1..4]);
            }
            5 => {
                let s = Springs::default();
                assert_eq!([s.stiffness, s.damping], r[1..3]);
                assert_eq!(s.max_stretch, None);
            }
            6 => {
                let s = Springs::breakable();
                assert_eq!([s.stiffness, s.damping, s.max_stretch.unwrap()], r[1..4]);
            }
            7 => {
                assert_eq!(r[2], r[3]);
                let material = Material::from_bulk(r[2], 1000.).unwrap();
                close(material.young, r[1]);
                close(
                    Material {
                        young: r[1],
                        ..brittle
                    }
                    .bulk(),
                    r[2],
                );
            }
            8 | 9 => {
                let law = if r[0] == 8. {
                    LinearElastic {
                        young: r[1],
                        poisson: r[2],
                        ..linear
                    }
                } else {
                    LinearElastic::from_shear(r[1], 1000., r[2]).unwrap()
                };
                let (bulk, shear) = law.moduli().unwrap();
                close(bulk, r[3]);
                close(shear, r[4]);
                let back = LinearElastic::from_moduli(r[3], r[4], 1000.).unwrap();
                close(back.young, r[1]);
                close(back.poisson, law.poisson);
            }
            10 => {
                assert_eq!(volume_correction(r[1], r[2], r[3]), Ok(r[4]));
                assert_eq!(r[4], r[5]);
            }
            11 => assert_eq!(influence(r[1], r[2]), Ok(r[3])),
            12 => {
                let bit = |k: usize| r[1] as usize >> k & 1 == 1;
                let flagged = NodeAttributes {
                    is_requiring_bonds: bit(0),
                    is_boundary: bit(1),
                    is_fluid: bit(2),
                    is_colliding: bit(3),
                    ..node
                };
                assert_eq!(f64::from(u8::from(flagged.is_requiring_collision())), r[2]);
            }
            _ => unreachable!(),
        }
    }
    assert_eq!(rows, 7 + 4 + 5 + 4 + 24 + 8 + 16);
}

/// Two nodes of 1 m3 and 1 kg at rest length 1 m that separate at `speed`
/// after a first displacement by `stretch`, as one law or as one part.
fn pair(stretch: f64, speed: f64, limits: LinearLimits, composite: bool) -> System {
    let node = |x: f64, v: f64| Node {
        position: Vec3::X * x,
        velocity: Vec3::X * v,
        volume: 1.,
        fixed: false,
        boundary: false,
    };
    let dt = 0.5;
    let start = stretch / dt;
    let nodes = vec![node(0., 0.), node(1., start)];
    let law = LinearElastic {
        density: 1.,
        ..LinearElastic::default()
    };
    let mut model = if composite {
        let part = Part {
            matter: Matter::Linear(law),
            nodes: vec![0, 1],
            horizon: None,
        };
        System::new_composite(nodes, vec![1.; 2], vec![part], 2., Vec3::ZERO)
    } else {
        System::new_linear(nodes, law, 2., Vec3::ZERO)
    }
    .unwrap();
    model.set_linear_limits(0, limits).unwrap();
    assert_eq!(model.linear_limits(0), Some(limits));
    // At rest length the elastic force is zero; cancel the damping force and
    // leave the speed asked for.
    let damping = model.response().forces[1];
    let push = damping * -1. + Vec3::X * ((speed - start) / dt);
    // The first half step moves the pair at the new speed.
    model.step(dt, &[damping, push]).unwrap();
    model
}

/// Force density of the pair: 3 K theta horizon/m at theta = 3 stretch and
/// m = horizon, K = 100 Pa.
const STIFFNESS: f64 = 900.;

#[test]
fn bulk_damping_adds_the_documented_force() {
    for composite in [false, true] {
        let free = pair(0.1, 0.2, LinearLimits::default(), composite);
        let limits = LinearLimits {
            bulk_damping: 7.,
            ..LinearLimits::default()
        };
        let damped = pair(0.1, 0.2, limits, composite);
        let x = free.nodes()[1].position.x - free.nodes()[0].position.x - 1.;
        assert!(x > 0.05);
        close(free.response().forces[0].x, STIFFNESS * x);
        // 0.5 times 18 r / (pi h^4) times the separation speed.
        let v = damped.nodes()[1].velocity.x - damped.nodes()[0].velocity.x;
        assert!(v > 0.1);
        let x = damped.nodes()[1].position.x - damped.nodes()[0].position.x - 1.;
        let expected = STIFFNESS * x + 9. * 7. / (PI * 16.) * v;
        close(damped.response().forces[0].x, expected);
        close(damped.force_densities(false).unwrap()[0], expected);
        let quirks = LinearLimits {
            compiled_quirks: true,
            ..limits
        };
        let compiled = pair(0.1, 0.2, quirks, composite);
        assert_eq!(compiled.nodes(), free.nodes());
        assert_eq!(compiled.response(), free.response());
    }
}

#[test]
fn stretched_linear_bonds_break_after_one_last_force() {
    for composite in [false, true] {
        let limits = LinearLimits {
            max_stretch: 0.05,
            ..LinearLimits::default()
        };
        let mut model = pair(0.1, 0.2, limits, composite);
        assert_eq!(model.response().breaks, [0]);
        assert!(model.response().forces[0].x > 0.);
        let speed = model.nodes()[0].velocity.x;
        assert_eq!(model.step(0.01, &[]), Ok(1));
        assert!(model.nodes()[0].velocity.x > speed);
        assert!(model.bonds()[0].broken && model.nodes()[0].boundary && model.nodes()[1].boundary);
        assert_eq!(model.damage().broken, 1);
        assert_eq!(model.damage().intact, 0);
        assert_eq!(model.response().forces, [Vec3::ZERO; 2]);
        assert_eq!(model.response().elastic_energy, 0.);
        assert_eq!(model.linear_states(0).unwrap()[0].weighted_volume, 0.);
        assert_eq!(model.step(0.01, &[]), Ok(0));

        // The extension 0.1 m counts against the rest length of 1 m, not
        // against the length.
        for (max_stretch, breaks) in [(0.095, 1), (0.105, 0)] {
            let near = LinearLimits {
                max_stretch,
                ..limits
            };
            let model = pair(0.1, 0.2, near, composite);
            assert_eq!(model.response().breaks.len(), breaks);
        }

        // The compiled class never breaks a bond, and a limit is not
        // reached at exactly its value.
        let quirks = LinearLimits {
            compiled_quirks: true,
            ..limits
        };
        let mut compiled = pair(0.1, 0.2, quirks, composite);
        assert_eq!(compiled.step(0.01, &[]), Ok(0));
        assert_eq!(compiled.damage().broken, 0);
        let zero = LinearLimits {
            max_stretch: 0.,
            ..limits
        };
        assert!(pair(0., 0., zero, composite).response().breaks.is_empty());
    }
}

#[test]
fn a_break_leaves_the_other_bonds_with_their_own_family() {
    let node = |x: f64| Node {
        position: Vec3::X * x,
        velocity: Vec3::ZERO,
        volume: 1.,
        fixed: false,
        boundary: false,
    };
    let law = LinearElastic {
        density: 1.,
        ..LinearElastic::default()
    };
    let mut model =
        System::new_linear(vec![node(0.), node(1.), node(2.)], law, 1.5, Vec3::ZERO).unwrap();
    let limits = LinearLimits {
        max_stretch: 0.05,
        ..LinearLimits::default()
    };
    model.set_linear_limits(0, limits).unwrap();
    // Stretch the bond 0-1 by 0.02 and the bond 1-2 by 0.1.
    let push = |x: f64| Vec3::X * x;
    model.step(1., &[push(0.), push(0.02), push(0.12)]).unwrap();
    assert_eq!(model.response().breaks, [1]);
    model.step(1e-9, &[]).unwrap();
    let states = model.linear_states(0).unwrap();
    assert_eq!(states[0].weighted_volume, 1.5);
    assert_eq!(states[1].weighted_volume, 1.5);
    assert_eq!(states[2].weighted_volume, 0.);
    let x = model.nodes()[1].position.x - model.nodes()[0].position.x - 1.;
    close(model.response().forces[0].x, STIFFNESS * x);
    assert_eq!(model.response().forces[2], Vec3::ZERO);
}

#[test]
fn invalid_values_are_rejected() {
    for (bulk, density) in [
        (0., 1.),
        (-1., 1.),
        (f64::NAN, 1.),
        (1., 0.),
        (1., f64::INFINITY),
    ] {
        assert_eq!(Material::from_bulk(bulk, density), Err(Error::InvalidInput));
    }
    for (bulk, shear, density) in [
        (0., 1., 1.),
        (1., 0., 1.),
        (1., -1., 1.),
        (f64::NAN, 1., 1.),
        (1., 1., 0.),
        (f64::INFINITY, 1., 1.),
    ] {
        assert!(LinearElastic::from_moduli(bulk, shear, density).is_err());
    }
    for (d, h, v) in [
        (-1., 1., 1.),
        (0., 0., 1.),
        (0., 1., 0.),
        (f64::NAN, 1., 1.),
        (0., f64::INFINITY, 1.),
    ] {
        assert_eq!(volume_correction(d, h, v), Err(Error::InvalidInput));
    }
    for (d, h) in [
        (0., 1.),
        (-1., 1.),
        (1., 0.),
        (f64::NAN, 1.),
        (1e-300, 1e300),
    ] {
        assert_eq!(influence(d, h), Err(Error::InvalidInput));
    }
    let mut model = pair(0.1, 0.2, LinearLimits::default(), true);
    let state = model.clone();
    for (bulk_damping, max_stretch) in [(-1., 1.), (f64::NAN, 1.), (0., -1.), (0., f64::INFINITY)] {
        let limits = LinearLimits {
            bulk_damping,
            max_stretch,
            compiled_quirks: false,
        };
        assert_eq!(model.set_linear_limits(0, limits), Err(Error::InvalidInput));
    }
    let overflow = LinearLimits {
        bulk_damping: 1e308,
        ..LinearLimits::default()
    };
    assert_eq!(
        model.set_linear_limits(0, overflow),
        Err(Error::NumericalFailure)
    );
    assert!(model.set_linear_limits(1, LinearLimits::default()).is_err());
    assert_eq!(model, state);
    let nodes = model.nodes().to_vec();
    let mut springs = System::new_springs(nodes, Springs::default(), 2., Vec3::ZERO).unwrap();
    assert!(springs
        .set_linear_limits(0, LinearLimits::default())
        .is_err());
    assert_eq!(springs.linear_limits(0), None);
}
