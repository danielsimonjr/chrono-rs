//! Smooth contact between two independently specified XYZ triangle surfaces.
use chrono_rs::{
    fea::{Mesh, TriangleContact},
    math::Vec3,
    physics::{HertzMaterial, Smc, SmcAdhesion, SmcMaterial, SmcModel},
    truss::SmcSurface,
};

const DT: f64 = 0.125;
const SLIDING: Vec3 = Vec3::new(0.5, 0., -0.5);
const HIT: TriangleContact = TriangleContact {
    first: [0, 1, 2],
    second: [3, 4, 5],
    point_a: Vec3::new(0.25, 0.25, 3. / 32.),
    point_b: Vec3::new(0.25, 0.25, 1. / 32.),
    normal: Vec3::Z,
    distance: -1. / 16.,
    friction: 0.5,
};

fn surfaces() -> [SmcSurface; 2] {
    [
        SmcSurface {
            restitution: 0.75,
            coefficients: SmcMaterial {
                kn: 64.,
                kt: 8.,
                gn: 4.,
                gt: 2.,
                adhesion: 1.,
                adhesion_dmt: 8.,
            },
            elasticity: HertzMaterial {
                young: 128.,
                poisson: 0.,
            },
        },
        SmcSurface {
            restitution: 0.5,
            coefficients: SmcMaterial {
                kn: 192.,
                kt: 24.,
                gn: 12.,
                gt: 6.,
                adhesion: 3.,
                adhesion_dmt: 4.,
            },
            elasticity: HertzMaterial {
                young: 120.,
                poisson: 0.25,
            },
        },
    ]
}

fn hooke() -> Smc {
    Smc {
        model: SmcModel::Hooke,
        use_material_properties: false,
        slip_threshold: 0.5,
        ..Smc::default()
    }
}

fn scene(speed: Vec3) -> Mesh {
    let mut mesh = Mesh::default();
    for z in [0., 0.125] {
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
            mesh.add_node_with_mass(p + Vec3::Z * z, false, 2.).unwrap();
        }
    }
    for id in HIT.second {
        mesh.set_velocity(id, speed).unwrap();
    }
    mesh
}

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn check(settings: Smc, speed: Vec3, expected: Vec3) {
    for reverse in [false, true] {
        let mut pair = surfaces();
        if reverse {
            pair.reverse();
        }
        let mut mesh = scene(speed);
        let forces = mesh.step_smc_pair(DT, &[HIT], settings, pair).unwrap();
        assert_eq!(forces.len(), 1);
        close(forces[0], expected);
        assert_eq!(mesh.time(), DT);
        for (ids, initial, sign) in [(HIT.first, Vec3::ZERO, -1.), (HIT.second, speed, 1.)] {
            for (id, weight) in ids.into_iter().zip([0.5, 0.25, 0.25]) {
                let node = mesh.node(id).unwrap();
                close(
                    (node.velocity - initial) * node.mass,
                    expected * (sign * weight * DT),
                );
            }
        }
    }
}

#[test]
fn hooke_mixes_coefficients_and_preserves_damping_without_one_step_slip() {
    // Mean coefficients are 128,16,8,4. The reduced mass is 1/2 kg.
    // Normal load is 8 + 2 - 1 = 9 N. Exactly at the slip threshold,
    // tangential stiffness and damping each contribute 1 N.
    check(hooke(), SLIDING, Vec3::new(-2., 0., 9.));
    check(
        Smc {
            one_step: false,
            ..hooke()
        },
        SLIDING,
        Vec3::new(-1., 0., 9.),
    );
    check(
        Smc {
            slip_threshold: 0.501,
            ..hooke()
        },
        SLIDING,
        Vec3::Z * 9.,
    );
    // Chrono currently uses Hooke and constant adhesion for these options.
    check(
        Smc {
            model: SmcModel::Flores,
            adhesion: SmcAdhesion::Perko,
            ..hooke()
        },
        SLIDING,
        Vec3::new(-2., 0., 9.),
    );
}

#[test]
fn dmt_uses_the_smaller_coefficient_and_the_selected_radius() {
    let dmt = Smc {
        adhesion: SmcAdhesion::Dmt,
        ..hooke()
    };
    check(dmt, SLIDING, Vec3::new(-2., 0., 10. - 4. * 0.1_f64.sqrt()));
    let custom = Smc {
        effective_radius: Some(0.25),
        ..dmt
    };
    check(custom, SLIDING, Vec3::new(-2., 0., 8.));
    // Direct Hertz coefficients scale both force terms by R sqrt(overlap)
    // before the 2 N DMT attraction is subtracted.
    check(
        Smc {
            model: SmcModel::Hertz,
            ..custom
        },
        SLIDING,
        Vec3::new(-2. / 16., 0., 10. / 16. - 2.),
    );
}

#[test]
fn plain_coulomb_uses_per_hit_friction_before_adhesion() {
    // Direct PlainCoulomb omits reduced mass in damping.
    // Repulsion is (128 / 16 + 8 / 2) sqrt(1/16) = 3 N.
    let settings = Smc {
        model: SmcModel::PlainCoulomb,
        ..hooke()
    };
    let mut mesh = scene(SLIDING);
    let hits = [
        HIT,
        TriangleContact {
            friction: 0.125,
            ..HIT
        },
    ];
    let forces = mesh.step_smc_pair(DT, &hits, settings, surfaces()).unwrap();
    let scale = 3. * 2.5_f64.tanh();
    assert_eq!(forces.len(), 2);
    close(forces[0], Vec3::new(-0.5 * scale, 0., 2.));
    close(forces[1], Vec3::new(-0.125 * scale, 0., 2.));
}

#[test]
fn material_hertz_combines_elastic_compliances_and_minimum_restitution() {
    // Both Young compliances are 1/128. With sqrt(R delta) = 1/8
    // the normal tangent is 16 N/m and the elastic force is 2/3 N.
    // Chrono combines the shear compliances 1/32 and 7/192 in f32.
    let kt = f64::from((1. / 32. + 7_f32 / 192.).recip());
    let log_e = f64::from(0.5_f64.ln() as f32);
    let beta = -log_e / log_e.hypot(std::f64::consts::PI);
    let damping = |k: f64| 2. * beta * (5. * k / 12.).sqrt();
    let tangential = (kt * DT + damping(kt)) / 32.;
    let normal = 2. / 3. + damping(16.) - 1.;
    assert!(tangential < HIT.friction * normal);
    let settings = Smc {
        effective_radius: Some(0.25),
        ..Smc::default()
    };
    check(
        settings,
        Vec3::new(1. / 32., 0., -1.),
        Vec3::new(-tangential, 0., normal),
    );
}

#[test]
fn invalid_settings_and_either_bad_surface_leave_both_triangles_unchanged() {
    let mut mesh = scene(SLIDING);
    mesh.set_load(3, Vec3::Y).unwrap();
    let initial = mesh.clone();
    let mut reject = |settings, pair| {
        assert!(mesh.step_smc_pair(DT, &[HIT], settings, pair).is_err());
        assert_eq!(mesh.time(), initial.time());
        for id in 0..6 {
            let a = mesh.node(id).unwrap();
            let b = initial.node(id).unwrap();
            assert_eq!(
                (a.position, a.velocity, a.load),
                (b.position, b.velocity, b.load)
            );
        }
    };
    for settings in [
        Smc {
            slip_threshold: 0.,
            ..hooke()
        },
        Smc {
            impact_velocity: f64::NAN,
            ..hooke()
        },
        Smc {
            effective_radius: Some(-1.),
            ..hooke()
        },
        Smc {
            effective_radius: Some(f64::INFINITY),
            ..hooke()
        },
    ] {
        reject(settings, surfaces());
    }
    for id in 0..2 {
        let mut pair = surfaces();
        pair[id].coefficients.adhesion_dmt = -1.;
        reject(hooke(), pair);
        let mut pair = surfaces();
        pair[id].restitution = 1.01;
        reject(Smc::default(), pair);
        let mut pair = surfaces();
        pair[id].elasticity.poisson = 0.5;
        reject(Smc::default(), pair);
        let mut pair = surfaces();
        pair[id].elasticity.young = f64::NAN;
        reject(Smc::default(), pair);
    }
    let mut control = initial;
    let retry = |m: &mut Mesh| m.step_smc_pair(DT, &[HIT], hooke(), surfaces()).unwrap();
    assert_eq!(retry(&mut mesh), retry(&mut control));
}
