//! Replay `figureOutTouchedSD` (`ChDemSMC.cuh`) and `SDTripletID`
//! (`ChDemHelpers.cuh`) against the host build of `dem-subdomains.sh`, and
//! check `MAX_COUNT_OF_SPHERES_PER_SD` of `ChDemDefines.h`. Integers must be
//! equal: the tolerance is zero.
use chrono_rs::{
    dem::{
        units::{
            LocalPosition, OccupancyError, SimulationUnits, UnitSettings,
            MAX_SPHERES_PER_SUBDOMAIN, MAX_SUBDOMAINS_PER_SPHERE, SPHERES_PER_SUBDOMAIN,
        },
        Material,
    },
    math::Vec3,
};

fn base() -> SimulationUnits {
    SimulationUnits::new(&settings()).unwrap()
}

fn settings() -> UnitSettings {
    let none = Material {
        young: 0.,
        poisson: 0.,
        restitution: 0.,
    };
    UnitSettings {
        radius: 1.,
        density: 1.,
        size: Vec3::new(10., 10., 10.),
        origin: Vec3::ZERO,
        gravity: Vec3::new(0., 0., -9.81),
        step: 1e-4,
        psi: (32, 16, 1.),
        min_length: true,
        normal_stiffness: [1e5, 1e5],
        materials: [none, none],
        material_law: false,
        mesh: None,
        tangential: [0.; 2],
        normal_damping: [0.; 2],
        tangential_damping: [0.; 2],
        cohesion: 0.,
        adhesion: 0.,
        rolling: [0.; 2],
        compiled_quirks: false,
    }
}

fn units(subdomains: [u32; 3], size: [u32; 3], radius: u32) -> SimulationUnits {
    SimulationUnits {
        subdomains,
        subdomain_size: size,
        radius,
        ..base()
    }
}

#[test]
fn touched_subdomains_match_the_compiled_kernel() {
    let text = include_str!("dem-subdomains.csv");
    let mut rows = 0;
    let mut owner_skipped = 0;
    for line in text.lines() {
        let v: Vec<i64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(v.len(), 22);
        let u = |k: usize| v[k] as u32;
        let su = units([u(1), u(2), u(3)], [u(4), u(5), u(6)], u(7));
        let owner = su.subdomain_of([v[8], v[9], v[10]]).unwrap();
        let grain = LocalPosition {
            subdomain: owner,
            offset: [v[11] as i32, v[12] as i32, v[13] as i32],
        };
        let slots = su.touched_subdomains(grain).unwrap();
        let expected: Vec<Option<u32>> = v[14..]
            .iter()
            .map(|&s| (s >= 0).then_some(s as u32))
            .collect();
        assert_eq!(slots.to_vec(), expected, "{line}");
        owner_skipped += usize::from(!slots.contains(&Some(owner)));
        rows += 1;
    }
    assert_eq!(rows, 3244);
    // Grains wider than a subdomain overlap both neighbors but not the owner.
    assert!(owner_skipped > 0);
    assert_eq!(MAX_SUBDOMAINS_PER_SPHERE, 8);
}

#[test]
fn subdomain_triplets_outside_the_domain_have_no_id() {
    let su = units([2, 3, 4], [6, 6, 6], 2);
    assert_eq!(su.subdomain_of([1, 2, 3]), Some(23));
    // SDIDTriplet and getSDTripletFromID invert it.
    assert_eq!(su.triplet(23), Some([1, 2, 3]));
    assert_eq!(su.triplet(24), None);
    assert_eq!(su.subdomain_of([0, 0, 0]), Some(0));
    for t in [[2, 0, 0], [0, 3, 0], [0, 0, 4], [-1, 0, 0]] {
        assert_eq!(su.subdomain_of(t), None);
    }
    let past = LocalPosition {
        subdomain: 24,
        offset: [0; 3],
    };
    assert_eq!(su.touched_subdomains(past), None);
    assert_eq!(
        su.subdomain_occupancy(&[past]),
        Err(OccupancyError::InvalidGrain(0))
    );
}

#[test]
fn a_subdomain_holds_at_most_256_grains() {
    assert_eq!(MAX_SPHERES_PER_SUBDOMAIN, 256);
    let su = units([2, 2, 2], [100, 100, 100], 2);
    // Grains in the middle of subdomain 0 overlap it alone.
    let inner = LocalPosition {
        subdomain: 0,
        offset: [50, 50, 50],
    };
    // A grain at the lower corner of subdomain 7 overlaps all eight.
    let corner = LocalPosition {
        subdomain: 7,
        offset: [1, 1, 1],
    };
    let mut grains = vec![inner; 255];
    grains.push(corner);
    let counts = su.subdomain_occupancy(&grains).unwrap();
    assert_eq!(counts[&0], 256);
    assert_eq!(counts.len(), 8);
    assert!((1..8).all(|sd| counts[&sd] == 1));
    grains.push(inner);
    assert_eq!(
        su.subdomain_occupancy(&grains),
        Err(OccupancyError::Crowded {
            subdomain: 0,
            count: 257
        })
    );
    // A grain wider than its subdomain counts in the neighbors inside the
    // domain, never in its owner.
    let edge = units([1, 1, 1], [4, 4, 4], 3);
    let wide = LocalPosition {
        subdomain: 0,
        offset: [2, 2, 2],
    };
    assert_eq!(edge.subdomain_occupancy(&[wide]).unwrap().len(), 0);
    let su = units([3, 1, 1], [4, 100, 100], 3);
    let wide = LocalPosition {
        subdomain: 1,
        offset: [2, 50, 50],
    };
    let counts = su.subdomain_occupancy(&[wide, wide]).unwrap();
    assert_eq!(counts.into_iter().collect::<Vec<_>>(), [(0, 2), (2, 2)]);
}

#[test]
fn subdomains_span_about_three_and_a_half_diameters() {
    // AVERAGE_SPHERES_PER_SD_X_DIR, _Y_DIR and _Z_DIR: one constant.
    assert_eq!(SPHERES_PER_SUBDOMAIN, 3.5);
    // A 10 m box of 1 m grains: ceil(10 / 7) = 2 subdomains per axis.
    assert_eq!(base().subdomains, [2, 2, 2]);
    // 22 m: ceil(22 / 7) = 4; 15 m: ceil(15 / 7) = 3, rounded up to even.
    let mut settings_units = Vec::new();
    for size in [22., 15.] {
        let su = SimulationUnits::new(&UnitSettings {
            size: Vec3::new(size, 10., 10.),
            ..settings()
        })
        .unwrap();
        settings_units.push(su.subdomains[0]);
    }
    assert_eq!(settings_units, [4, 4]);
}
