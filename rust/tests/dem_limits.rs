//! Limits of `ChDemDefines.h`: `MAX_SPHERES_TOUCHED_BY_SPHERE` as
//! [MAX_PARTNERS], counted over grains and the boundaries whose history
//! shares the slots of `findContactPairInfo` (`ChDemHelpers.cuh`).
use chrono_rs::dem::{Dem, Error, Friction, Material, Mesh, Sphere, MAX_PARTNERS};
use chrono_rs::math::{Frame, Vec3};
use chrono_rs::surface::TriangleMesh;
use std::sync::Arc;

// Directions spread over a sphere (golden-angle spiral).
fn directions(count: usize) -> Vec<Vec3> {
    let golden = std::f64::consts::PI * (3. - 5_f64.sqrt());
    (0..count)
        .map(|k| {
            let z = 1. - 2. * (k as f64 + 0.5) / count as f64;
            let r = (1. - z * z).sqrt();
            let a = golden * k as f64;
            Vec3::new(r * a.cos(), r * a.sin(), z)
        })
        .collect()
}

// A grain of radius 0.5 at (5, 5, 5) with `count` grains 0.95 away.
fn cluster(count: usize) -> Dem {
    let mut d = Dem::new(
        0.5,
        1.,
        1e4,
        0.,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::new(10., 10., 10.),
    )
    .unwrap();
    let centre = Vec3::new(5., 5., 5.);
    d.add_particle(centre, Vec3::ZERO).unwrap();
    for n in directions(count) {
        d.add_particle(centre + n * 0.95, Vec3::ZERO).unwrap();
    }
    d
}

fn neighbors_of_centre(d: &Dem) -> usize {
    let c = d.particles()[0].position;
    d.particles()[1..]
        .iter()
        .filter(|p| (p.position - c).norm() < 1.)
        .count()
}

#[test]
fn twelve_grain_partners_are_accepted_and_thirteen_rejected() {
    assert_eq!(MAX_PARTNERS, 12);
    let mut d = cluster(12);
    assert_eq!(neighbors_of_centre(&d), 12);
    assert_eq!(d.step(1e-4), Ok(()));
    assert!(d.contact_count() >= 12);

    let mut d = cluster(13);
    let before = d.checkpoint().unwrap();
    assert_eq!(d.step(1e-4), Err(Error::TooManyPartners));
    assert_eq!(d.checkpoint().unwrap(), before);
    assert_eq!(d.time(), 0.);
    // Every friction mode counts the grains.
    let friction = Friction {
        coefficient: 0.5,
        stiffness: 1e3,
        damping: 0.,
    };
    assert!(d.set_multi_step_friction(friction));
    assert_eq!(d.step(1e-4), Err(Error::TooManyPartners));
    // Fixing two partners together does not drop their contact with the
    // free centre.
    assert!(d.set_fixed(1, true) && d.set_fixed(2, true));
    assert_eq!(d.step(1e-4), Err(Error::TooManyPartners));
}

// A grain in a corner of the box touches three walls.
fn corner(partners: usize) -> Dem {
    let mut d = Dem::new(
        0.5,
        1.,
        1e4,
        0.,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::new(10., 10., 10.),
    )
    .unwrap();
    let centre = Vec3::new(0.45, 0.45, 0.45);
    d.add_particle(centre, Vec3::ZERO).unwrap();
    // Partners on the open octant only, away from the walls.
    let mut added = 0;
    for n in directions(64) {
        if added == partners {
            break;
        }
        let p = centre + n * 0.95;
        if p.x > 0.55 && p.y > 0.55 && p.z > 0.55 {
            let far = d
                .particles()
                .iter()
                .skip(1)
                .all(|q| (q.position - p).norm() > 0.3);
            if far {
                d.add_particle(p, Vec3::ZERO).unwrap();
                added += 1;
            }
        }
    }
    assert_eq!(added, partners);
    d
}

#[test]
fn walls_share_the_slots_only_when_their_history_is_kept() {
    let friction = Friction {
        coefficient: 0.5,
        stiffness: 1e3,
        damping: 0.,
    };
    // Frictionless and single-step: walls take no slot.
    let mut d = corner(4);
    let mut free = cluster(12);
    assert_eq!(free.step(1e-4), Ok(()));
    assert_eq!(d.step(1e-4), Ok(()));
    let mut d = corner(4);
    assert!(d.set_friction(friction));
    assert_eq!(d.step(1e-4), Ok(()));
    // Multi-step: three walls and four grains fit, so do nine more slots.
    let mut d = corner(4);
    assert!(d.set_multi_step_friction(friction));
    assert_eq!(d.step(1e-4), Ok(()));
    // Planes behind the walls add slots until the thirteenth fails.
    let mut d = corner(4);
    assert!(d.set_multi_step_friction(friction));
    for k in 0..5 {
        let plane = chrono_rs::dem::Plane {
            position: Vec3::new(0.01 * k as f64, 0., 0.),
            normal: Vec3::X,
            velocity: Vec3::ZERO,
            spin: 0.,
        };
        d.add_plane(plane).unwrap();
    }
    // 4 grains + 3 walls + 5 planes = 12.
    assert_eq!(d.step(1e-4), Ok(()));
    let plane = chrono_rs::dem::Plane {
        position: Vec3::new(0.05, 0., 0.),
        normal: Vec3::X,
        velocity: Vec3::ZERO,
        spin: 0.,
    };
    let id = d.add_plane(plane).unwrap();
    let before = d.checkpoint().unwrap();
    assert_eq!(d.step(1e-4), Err(Error::TooManyPartners));
    assert_eq!(d.checkpoint().unwrap(), before);
    // A disabled plane takes no slot.
    let bc = d.boundary_id(chrono_rs::dem::boundary::BoundaryKind::Plane(id));
    assert!(d.disable_boundary(bc.unwrap()));
    assert_eq!(d.step(1e-4), Ok(()));
}

#[test]
fn material_law_counts_walls_spheres_and_meshes() {
    let steel = Material {
        young: 1e5,
        poisson: 0.3,
        restitution: 0.5,
    };
    let make = |mu: f64| {
        let mut d = Dem::from_materials(
            0.5,
            1.,
            steel,
            steel,
            mu,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::new(10., 10., 10.),
        )
        .unwrap();
        d.add_particle(Vec3::new(0.45, 5., 5.), Vec3::ZERO).unwrap();
        d
    };
    // One wall plus eleven boundary spheres behind it.
    let fill = |d: &mut Dem, count: usize| {
        for k in 0..count {
            let sphere = Sphere {
                center: Vec3::new(-0.5 + 0.001 * k as f64, 5., 5.),
                radius: 0.5,
                mass: 1.,
                velocity: Vec3::ZERO,
                angular_velocity: Vec3::ZERO,
                outward: false,
                fixed: true,
            };
            d.add_sphere(sphere).unwrap();
        }
    };
    let mut d = make(0.5);
    fill(&mut d, 11);
    assert_eq!(d.step(1e-5), Ok(()));
    let mut d = make(0.5);
    fill(&mut d, 12);
    assert_eq!(d.step(1e-5), Err(Error::TooManyPartners));
    // Without friction the law keeps no history: no slots.
    let mut d = make(0.);
    fill(&mut d, 12);
    assert_eq!(d.step(1e-5), Ok(()));
    // A mesh takes one slot, whatever the faces touched.
    let mut d = make(0.5);
    fill(&mut d, 10);
    let vertices = vec![
        Vec3::new(0.4, 4., 4.),
        Vec3::new(0.4, 6., 4.),
        Vec3::new(0.4, 5., 6.),
        Vec3::new(0.4, 4., 4.5),
        Vec3::new(0.4, 6., 4.5),
        Vec3::new(0.4, 5., 6.5),
    ];
    let mesh = Mesh {
        surface: Arc::new(TriangleMesh::new(vertices, vec![[0, 1, 2], [3, 4, 5]]).unwrap()),
        frame: Frame::IDENTITY,
        mass: 1.,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    };
    d.add_mesh(mesh).unwrap();
    assert_eq!(d.step(1e-5), Ok(()));
    fill(&mut d, 1);
    assert_eq!(d.step(1e-5), Err(Error::TooManyPartners));
}
