//! `CollisionSystem::rigid_particle` (ChNarrowphase::ProcessRigidParticle)
//! and `set_family` called directly: the reach of a particle on the grid,
//! the limits, the family masks and the point of an MPR contact. The
//! compiled replays are in multicore_particles.rs and multicore_fluid.rs.

use chrono_rs::collision::system::{
    BodyState, CollisionSystem, ModelShape, ShapeInstance, MAX_PARTICLE_BIN_ENTRIES,
    MAX_RIGID_NEIGHBORS,
};
use chrono_rs::math::{Quat, Vec3};

const RADIUS: f64 = 0.1;
const ENVELOPE: f64 = 0.005;
const ALL: (i16, i16) = (1, 0x7fff);

fn state(position: Vec3) -> BodyState {
    BodyState {
        position,
        rotation: Quat::IDENTITY,
        active: true,
        collide: true,
    }
}

fn system(shapes: &[ModelShape], bins: [u32; 3]) -> CollisionSystem {
    let mut sys = CollisionSystem::new(false);
    sys.set_envelope(ENVELOPE).unwrap();
    sys.set_grid_resolution(bins).unwrap();
    for (body, shape) in shapes.iter().enumerate() {
        let instance = ShapeInstance {
            shape: shape.clone(),
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        sys.add(body, ALL.0, ALL.1, &[instance]).unwrap();
    }
    sys
}

#[test]
fn a_particle_enters_the_bins_within_its_kernel_radius_and_envelope() {
    // Bins of 0.0342 m on X and Y and 0.1026 m on Z. A particle at a corner
    // of the grid reaches 0.105 m = r + e: past three bins (0.1026 m) on X
    // and Y and past one on Z, so it enters 8 x 8 x 4 = 256 bins; without
    // the envelope, or as a sphere, it would enter fewer. 4096 of them make
    // the largest list; one more particle is refused.
    let bins = [32, 32, 12];
    let size = |s: f64, n: u32| s * f64::from(n) / 1.002 - 2. * ENVELOPE;
    let half = Vec3::new(
        0.5 * size(0.0342, 32),
        0.5 * size(0.0342, 32),
        0.5 * size(0.1026, 12),
    );
    let sys = system(&[ModelShape::Box { half }], bins);
    let outcome = sys.run(&[state(Vec3::ZERO)]).unwrap();
    let grid = outcome.grid.as_ref().unwrap();
    let s = grid.bin_size;
    assert!((s.x - 0.0342).abs() < 1e-12 && (s.z - 0.1026).abs() < 1e-12);
    let corner = Vec3::new(
        grid.origin.x + 16. * s.x,
        grid.origin.y + 16. * s.y,
        grid.origin.z + 6. * s.z,
    );
    let count = MAX_PARTICLE_BIN_ENTRIES / 256;
    let many = vec![corner; count + 1];
    let most = sys.rigid_particle(&outcome, &many[..count], RADIUS, ALL);
    assert!(most.is_some());
    assert!(sys.rigid_particle(&outcome, &many, RADIUS, ALL).is_none());
}

#[test]
fn a_particle_below_the_grid_on_one_axis_is_refused() {
    // The step grows the grid by the particle box; a caller that does not
    // gets no contact list. C++ casts the negative bin to unsigned.
    let sys = system(&[ModelShape::Sphere { radius: 0.5 }], [4, 4, 4]);
    let outcome = sys.run(&[state(Vec3::ZERO)]).unwrap();
    let inside = [Vec3::new(0., 0., 0.3)];
    let found = sys.rigid_particle(&outcome, &inside, RADIUS, ALL).unwrap();
    assert_eq!(found.len(), 1);
    for axis in 0..3 {
        let mut p = [0.; 3];
        p[axis] = -0.5;
        let p = [Vec3::new(p[0], p[1], p[2])];
        assert!(sys.rigid_particle(&outcome, &p, RADIUS, ALL).is_none());
    }
}

#[test]
fn a_particle_keeps_its_first_32_contacts() {
    let count = MAX_RIGID_NEIGHBORS + 1;
    let sys = system(&vec![ModelShape::Sphere { radius: 0.5 }; count], [1, 1, 1]);
    let outcome = sys.run(&vec![state(Vec3::ZERO); count]).unwrap();
    let p = [Vec3::new(0., 0., 0.3)];
    let found = sys.rigid_particle(&outcome, &p, RADIUS, ALL).unwrap();
    assert_eq!(found.len(), MAX_RIGID_NEIGHBORS);
    let bodies: Vec<usize> = found.iter().map(|c| c.body).collect();
    assert_eq!(bodies, (0..MAX_RIGID_NEIGHBORS).collect::<Vec<_>>());
}

#[test]
fn both_family_masks_must_allow_the_contact() {
    // Shape: family bit 2, mask without bit 4.
    let mut sys = system(&vec![ModelShape::Sphere { radius: 0.5 }; 2], [2, 2, 2]);
    assert!(sys.set_family(0, 2, 0x7fff & !4));
    // Only the shapes of body 0 change.
    let families: Vec<_> = sys.shapes().iter().map(|s| (s.family, s.mask)).collect();
    assert_eq!(families, [(2, 0x7ffb), ALL]);
    let far = Vec3::new(5., 0., 0.);
    let outcome = sys.run(&[state(Vec3::ZERO), state(far)]).unwrap();
    let p = [Vec3::new(0., 0., 0.3)];
    let hits = |family| {
        let found = sys.rigid_particle(&outcome, &p, RADIUS, family);
        found.unwrap().len()
    };
    assert_eq!(hits((1, 0x7fff)), 1);
    assert_eq!(hits((1, 2)), 1);
    // The mask of the particle leaves the shape out, then the reverse.
    assert_eq!(hits((1, 0x7fff & !2)), 0);
    assert_eq!(hits((4, 0x7fff)), 0);
}

#[test]
fn an_mpr_contact_reports_the_point_on_the_shape() {
    // An ellipsoid has no closed form in PRIMS. The particle (radius 0.05)
    // sits 0.01 m inside the top of the semi-axis 0.3.
    let semi_axes = Vec3::new(0.5, 0.4, 0.3);
    let sys = system(&[ModelShape::Ellipsoid { semi_axes }], [2, 2, 2]);
    let outcome = sys.run(&[state(Vec3::ZERO)]).unwrap();
    let p = [Vec3::new(0., 0., 0.34)];
    let found = sys.rigid_particle(&outcome, &p, RADIUS, ALL).unwrap();
    assert_eq!(found.len(), 1);
    let c = found[0];
    assert!((c.normal.z - 1.).abs() < 1e-6);
    assert!((c.depth + 0.01).abs() < 1e-6);
    // The particle side is at 0.34 - 0.05 = 0.29.
    assert!((c.point.z - 0.3).abs() < 1e-6, "{c:?}");
}
