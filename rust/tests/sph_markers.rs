//! Marker types, reference arrays, node directions and the small marker functions against the C++
//! (src/tests/rust/sph-markers.sh, whose head names the rows).
#[path = "common/sph_replay.rs"]
mod sph_replay;

use chrono_rs::{
    cxx_text::stream,
    math::Vec3,
    sph::{
        boundary::{Method, Problem},
        crm::{Rheology, Viscosity},
        fea::node_directions_1d,
        grid::{copy_sorted_to_original, reorder_data},
        markers::*,
        run::{Config, Granular, Integrator, Particle, System},
        types::{real4, to_uint3, MarkerSet, Real2},
        Eos, Kernel,
    },
};
use sph_replay::{rows, vec3, Replay};

// Relative to max(1, |reference|); the largest error is 0.
static REPLAY: Replay = Replay::new(1e-15);

fn tagged(tag: f64) -> Vec<Vec<f64>> {
    let mut data = rows(include_str!("sph-markers.csv"));
    data.retain(|r| r[0] == tag);
    data.iter().map(|r| r[1..].to_vec()).collect()
}

fn all(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}");
    for (a, e) in actual.iter().zip(expected) {
        REPLAY.close(*a, *e, what);
    }
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn marker_types_match() {
    // In the order of the C++ enumeration.
    let types = [
        MarkerType::SphParticle,
        MarkerType::SphHelper,
        MarkerType::SphGhost,
        MarkerType::BceWall,
        MarkerType::BceRigid,
        MarkerType::BceFlex1d,
        MarkerType::BceFlex2d,
    ];
    let data = tagged(1.);
    for r in &data {
        let t = MarkerType::of_code(r[0]);
        assert_eq!(t, types[r[1] as usize], "{}", r[0]);
        assert_eq!(t.code(), r[2]);
    }
    assert_eq!(data.len(), 21);
}

#[test]
fn reference_arrays_and_counters_match() {
    let row = |r: &MarkerRun| vec![r.start as f64, r.end as f64, r.code.into(), r.phase.into()];
    let of = |tag: f64, c: usize| -> Vec<Vec<f64>> {
        let own = tagged(tag).into_iter().filter(|r| r[0] == c as f64);
        own.map(|r| r[1..].to_vec()).collect()
    };
    for c in 0..5 {
        let codes: Vec<f64> = of(2., c).concat();
        let runs = reference_array(&codes).unwrap();
        assert_eq!(runs.iter().map(row).collect::<Vec<_>>(), of(3., c));
        assert_eq!(mesh_runs(&runs).map(row).collect::<Vec<_>>(), of(4., c));
        let n = MarkerCounts::of(&runs).unwrap();
        let first_rigid = n.fluid + n.wall;
        let counts = [
            n.helper,
            n.ghost,
            n.fluid,
            n.wall,
            n.rigid,
            n.mesh_1d,
            n.mesh_2d,
            n.bce(),
            n.all(),
            n.fluid,
            first_rigid,
            first_rigid + n.rigid,
            first_rigid + n.rigid + n.mesh_1d,
        ];
        assert_eq!(vec![counts.map(|n| n as f64).to_vec()], of(5., c));
    }
    // The C++ throws for an unknown type.
    let unknown = reference_array(&[-1., 4.]).unwrap();
    assert_eq!(unknown[1].phase, 1);
    assert_eq!(MarkerCounts::of(&unknown), None);
    assert_eq!(reference_array(&[]), Some(vec![]));
    for bad in [f64::NAN, f64::INFINITY, 1e300] {
        assert_eq!(reference_array(&[-1., bad]), None);
    }
}

#[test]
fn node_directions_match() {
    let mesh = |dimension: f64| {
        let nodes: Vec<_> = (tagged(6.).into_iter())
            .filter(|r| r[0] == dimension)
            .map(|r| (vec3(&r[2..]), vec3(&r[5..])))
            .collect();
        let elements: Vec<_> = (tagged(7.).into_iter())
            .filter(|r| r[0] == dimension)
            .map(|r| [1, 2, 3].map(|k| r[k] as usize))
            .collect();
        let (at, along): (Vec<_>, Vec<_>) = nodes.into_iter().unzip();
        (at, along, elements)
    };
    let (nodes, expected, segments) = mesh(1.);
    let segments: Vec<_> = segments.iter().map(|s| [s[0], s[1]]).collect();
    let along = node_directions_1d(&nodes, &segments).unwrap();
    for (a, e) in along.iter().zip(&expected) {
        all(&xyz(*a), &xyz(*e), "calculateDirectionsMesh1D");
    }
    let bytes: Vec<u8> = tagged(8.).iter().map(|r| r[1] as u8).collect();
    let text = direction_text(&nodes, &along).unwrap();
    assert_eq!(text.as_bytes(), bytes);
    assert!(text.contains(&stream(nodes[1].x)));
    assert_eq!(direction_text(&nodes, &along[1..]), None);

    let (nodes, expected, triangles) = mesh(2.);
    let normals = unit_node_directions_2d(&nodes, &triangles).unwrap();
    assert_eq!(normals.len(), 9);
    for (a, e) in normals.iter().zip(&expected) {
        all(&xyz(*a), &xyz(*e), "calculateDirectionsMesh2D");
    }
    // A node of no triangle has no direction, and the others keep theirs.
    let mut more = nodes.clone();
    more.insert(0, Vec3::splat(5.));
    let shifted: Vec<_> = triangles.iter().map(|t| t.map(|i| i + 1)).collect();
    let more = unit_node_directions_2d(&more, &shifted).unwrap();
    assert_eq!(more[0], Vec3::ZERO);
    assert_eq!(more[1..], normals);
    // No area, normals that cancel, an index beyond the nodes, a position that is not finite.
    assert_eq!(unit_node_directions_2d(&nodes, &[[0, 1, 1]]), None);
    let corner = [Vec3::ZERO, Vec3::X, Vec3::Y];
    assert_eq!(
        unit_node_directions_2d(&corner, &[[0, 1, 2]]).unwrap(),
        [Vec3::Z; 3]
    );
    assert_eq!(
        unit_node_directions_2d(&corner, &[[0, 1, 2], [0, 2, 1]]),
        None
    );
    assert_eq!(unit_node_directions_2d(&nodes, &[[0, 1, 9]]), None);
    assert_eq!(
        unit_node_directions_2d(&[Vec3::splat(f64::NAN)], &triangles[..0]),
        None
    );
}

#[test]
fn marker_functions_match() {
    let four = |v: &[f64]| -> [f64; 4] { v[..4].try_into().unwrap() };
    for r in tagged(9.) {
        let below = |k| component_below(k, four(&r), four(&r[4..]));
        let below: Vec<f64> = (0..4).map(|k| below(k).unwrap().into()).collect();
        assert_eq!(below, r[8..]);
        assert_eq!(component_below(4, four(&r), four(&r[4..])), None);
    }
    for r in tagged(10.) {
        assert_eq!(is_invalid(r[0] as u32, r[1] as u32), r[2] == 1.);
    }
    for r in tagged(11.) {
        all(&[saxpy(r[0], r[1], r[2]), square(r[1])], &r[3..], "saxpy");
    }
    for r in tagged(12.) {
        let row = four(&r);
        let values = [
            fluid_pressure(row),
            fluid_viscosity(row),
            is_rigid(row).into(),
        ];
        assert_eq!(values, r[4..]);
    }
    let mut empty = 0;
    for r in tagged(13.) {
        let (start, end) = (r[0] as usize, r[1] as usize);
        let (mut one, mut three) = (r[2..7].to_vec(), r[2..7].to_vec());
        let (mut b, mut b3) = (r[7], vec3(&r[7..]));
        assert!(clear_row(start, end, &mut one, &mut b));
        assert!(clear_row(start, end, &mut three, &mut b3));
        assert_eq!((&one[..], &three[..]), (&r[10..15], &r[10..15]));
        assert_eq!((b, xyz(b3).to_vec()), (r[15], r[16..].to_vec()));
        empty += usize::from(start == end);
        // Beyond the matrix, or inverted: nothing changes.
        let kept = one.clone();
        let mut c = 3.;
        assert!(!clear_row(start, 6, &mut one, &mut c));
        assert!(!clear_row(2, 1, &mut one, &mut c));
        assert_eq!((one, c), (kept, 3.));
    }
    assert_eq!(empty, 4);
    for r in tagged(14.) {
        assert_eq!(xyz(sgn3(vec3(&r))), r[3..]);
        assert_eq!(sgn(r[0]), r[3]);
    }
    let lid = tagged(15.);
    for r in &lid {
        assert_eq!(xyz(lid_velocity(vec3(r))), r[3..]);
    }
    assert!(lid.iter().any(|r| r[3] == 1.) && lid.iter().any(|r| r[3] == 0.));
    for r in tagged(16.) {
        assert_eq!(xyz(Real2 { x: r[0], y: r[1] }.into()), r[2..5]);
        assert_eq!(real4(vec3(&r[5..]), r[8]), r[9..13]);
        let int = [13, 14, 15].map(|k| r[k] as i32);
        assert_eq!(to_uint3(int).map(f64::from), r[16..]);
    }
}

// The four CopySortedToOriginal functions, and GetPositions and GetVelocities by index. The
// invasive ones leave the original order in the sorted array; the port keeps that array.
#[test]
fn copies_between_the_orders_match() {
    let data = tagged(17.);
    let order: Vec<u32> = data.iter().map(|r| r[1] as u32).collect();
    let sorted: Vec<[f64; 4]> = data.iter().map(|r| r[2..6].try_into().unwrap()).collect();
    let sorted3: Vec<Vec3> = data.iter().map(|r| vec3(&r[2..])).collect();
    let codes = vec![-1.; order.len()];
    let mut four = vec![[0.; 4]; order.len()];
    let mut three = vec![Vec3::ZERO; order.len()];
    let n = order.len();
    assert!(copy_sorted_to_original(
        MarkerSet::All,
        &codes,
        &order,
        n,
        &sorted,
        &mut four
    ));
    assert!(copy_sorted_to_original(
        MarkerSet::All,
        &codes,
        &order,
        n,
        &sorted3,
        &mut three
    ));
    for (i, r) in data.iter().enumerate() {
        assert_eq!(four[i], r[6..10], "Invasive_R4");
        assert_eq!(four[i], r[10..14], "NonInvasive_R4");
        assert_eq!(xyz(three[i]), r[14..17], "Invasive_R3");
        assert_eq!(xyz(three[i]), r[17..20], "NonInvasive_R3");
        assert_eq!(four[i], r[20..24], "the sorted array of Invasive_R4");
    }
    let data = tagged(18.);
    // Get(Real3, i).
    assert_eq!([0, 1, 2].map(|k| sorted3[0][k]), tagged(17.)[0][2..5]);
    let list: Vec<u32> = data.iter().map(|r| r[1] as u32).collect();
    let positions = reorder_data(&list, &sorted3).unwrap();
    let velocities = reorder_data(&list, &three).unwrap();
    for (k, r) in data.iter().enumerate() {
        assert_eq!(xyz(positions[k]), r[2..5], "GetPositions");
        assert_eq!(xyz(velocities[k]), r[5..8], "GetVelocities");
    }
    assert_eq!(reorder_data(&[12], &sorted3), None);
}

fn config(problem: f64, h: f64) -> Config {
    Config {
        problem: if problem == 0. {
            Problem::Cfd
        } else {
            Problem::Crm
        },
        kernel: Kernel::CubicSpline,
        d0: 0.1,
        h,
        rho0: 1000.,
        mu0: 0.001,
        sound_speed: 30.,
        eos: Eos::Isothermal,
        base_pressure: 0.,
        viscosity: Viscosity::ArtificialUnilateral,
        artificial_viscosity: 0.1,
        use_delta_sph: false,
        density_delta: 0.1,
        eps_min_dis: 0.01,
        gravity: Vec3::new(0., 0., -9.81),
        body_force: Vec3::ZERO,
        free_surface_threshold: 2.4,
        shifting: None,
        granular: Granular {
            rheology: if problem == 2. {
                Rheology::Mcc
            } else {
                Rheology::MuOfI
            },
            young_modulus: 1e6,
            poisson_ratio: 0.3,
            mu_fric_s: 0.7,
            mu_fric_2: 0.7,
            mu_i0: 0.03,
            average_diameter: 0.005,
            cohesion: 0.,
            mcc_m: 1.,
            mcc_kappa: 0.01,
            mcc_lambda: 0.05,
            mcc_v_lambda: 2.,
        },
        integrator: Integrator::Rk2,
        domain_min: Vec3::splat(-4.),
        domain_max: Vec3::splat(4.),
        periodic: [false; 3],
        density_reinit_steps: i32::MAX as u32,
        proximity_search_steps: 1,
        variable_time_step: false,
        boundary_method: Method::Adami,
        consistent_gradient: false,
        consistent_laplacian: false,
    }
}

// AddSphParticle, for a new system and for a particle of a system.
#[test]
fn particles_take_the_state_of_add_sph_particle() {
    for r in tagged(19.) {
        let particle = Particle {
            position: vec3(&r[1..]),
            density: r[4],
            pressure: r[5],
            viscosity: r[6],
            velocity: vec3(&r[7..]),
            tau_diag: vec3(&r[10..]),
            tau_off: vec3(&r[13..]),
            consolidation_pressure: r[16],
        };
        let c = config(r[0], r[17]);
        let plain = Particle {
            position: Vec3::splat(1.),
            tau_off: Vec3::ZERO,
            ..particle
        };
        let mut s = System::new(c, &[plain, plain], &[Vec3::splat(-1.)]).unwrap();
        let before = s.clone();
        assert!(s.set_particle(1, &particle));
        for (a, i) in [
            (System::new(c, &[particle], &[]).unwrap().state(), 0),
            (s.state(), 1),
        ] {
            let row = [
                &xyz(a.position[i])[..],
                &[r[17]],
                &xyz(a.velocity[i]),
                &a.rho_pres_mu[i],
                &xyz(a.tau_diag[i]),
                &xyz(a.tau_off[i]),
                &xyz(a.pc_ev_sv[i]),
            ]
            .concat();
            all(&row, &r[18..], "AddSphParticle");
        }
        for k in [0, 2] {
            assert_eq!(s.state().position[k], before.state().position[k]);
            assert_eq!(s.state().tau_off[k], before.state().tau_off[k]);
        }
        let mut s = before.clone();
        // The wall marker is no particle.
        assert!(!s.set_particle(2, &particle));
        for bad in [
            Particle {
                viscosity: -1.,
                ..particle
            },
            Particle {
                viscosity: f64::NAN,
                ..particle
            },
            Particle {
                tau_off: Vec3::splat(f64::INFINITY),
                ..particle
            },
            Particle {
                density: 0.,
                ..particle
            },
        ] {
            assert!(!s.set_particle(0, &bad));
            assert!(System::new(c, &[bad], &[]).is_none());
        }
        assert_eq!(s.state(), before.state());
    }
    println!("largest error {:e}", REPLAY.largest());
}
