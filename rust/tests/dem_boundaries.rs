//! Boundary IDs of ChSystemDem and the switches on them: DisableBCbyID,
//! EnableBCbyID, the track_forces flag, GetBCReactionForces,
//! SetBCOffsetFunction (GranPositionFunction), SetBCPlaneRotation,
//! SetBCSpherePosition, SetBCSphereVelocity, SetBDFixed, SetBDCenter and
//! setBDWallsMotionFunction. Closed-form values of the coefficient law:
//! a grain of radius 1 at 0.25 m overlap with stiffness 200 N/m feels
//! sqrt(0.25) * 200 * 0.25 = 25 N.
use chrono_rs::{
    dem::{
        boundary::{
            BoundaryKind, Plate, PositionFunction, MAX_POSITION_SAMPLES, RESERVED_BOUNDARY_IDS,
        },
        device::{DeviceError, Setup},
        Cone, Cylinder, Dem, Error, Friction, Plane, Sphere,
    },
    math::Vec3,
};
use std::sync::Arc;

const FLOOR: Plane = Plane {
    position: Vec3::ZERO,
    normal: Vec3::Z,
    velocity: Vec3::ZERO,
    spin: 0.,
};

const BALL: Sphere = Sphere {
    center: Vec3::new(5., 5., 5.),
    radius: 1.,
    mass: 4.,
    velocity: Vec3::ZERO,
    angular_velocity: Vec3::ZERO,
    outward: false,
    fixed: false,
};

fn bed() -> Dem {
    Dem::new(
        1.,
        2.,
        200.,
        0.,
        Vec3::ZERO,
        Vec3::new(-10., -10., -10.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap()
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} != {expected:?}"
    );
}

#[test]
fn ids_follow_the_reserved_walls_in_the_order_of_creation() {
    let mut d = bed();
    assert_eq!(RESERVED_BOUNDARY_IDS, 6);
    assert_eq!(d.boundary_id_count(), 6);
    let cylinder = Cylinder {
        center: Vec3::ZERO,
        radius: 8.,
        outward: false,
        velocity: Vec3::ZERO,
        spin: 0.,
    };
    let cone = Cone {
        tip: Vec3::new(0., 0., -9.),
        slope: 1.,
        hmin: -9.5,
        hmax: 9.5,
        outward: false,
        velocity: Vec3::ZERO,
    };
    d.add_cylinder(cylinder).unwrap();
    d.add_plane(FLOOR).unwrap();
    d.add_sphere(BALL).unwrap();
    d.add_cone(cone).unwrap();
    d.add_plane(FLOOR).unwrap();
    let kinds = [
        BoundaryKind::Cylinder(0),
        BoundaryKind::Plane(0),
        BoundaryKind::Sphere(0),
        BoundaryKind::Cone(0),
        BoundaryKind::Plane(1),
    ];
    assert_eq!(d.boundary_id_count(), 11);
    for (k, kind) in kinds.into_iter().enumerate() {
        assert_eq!(d.boundary_kind(6 + k), Some(kind));
        assert_eq!(d.boundary_id(kind), Some(6 + k));
    }
    for wall in 0..6 {
        assert_eq!(d.boundary_kind(wall), Some(BoundaryKind::Wall(wall)));
        assert_eq!(d.boundary_id(BoundaryKind::Wall(wall)), Some(wall));
        assert_eq!(d.is_boundary_active(wall), Some(true));
    }
    assert_eq!(d.boundary_kind(11), None);
    assert_eq!(d.boundary_id(BoundaryKind::Wall(6)), None);
    assert_eq!(d.boundary_id(BoundaryKind::Plane(2)), None);
    // The six walls are reserved: no switch acts on them.
    let before = d.checkpoint().unwrap();
    for id in [0, 5, 11, usize::MAX] {
        assert!(!d.disable_boundary(id));
        assert!(!d.enable_boundary(id));
        assert!(!d.set_boundary_force_tracking(id, false));
        assert!(!d.set_boundary_offset(id, PositionFunction::Zero));
        assert_eq!(d.boundary_reaction(id), None);
    }
    assert_eq!(d.checkpoint().unwrap(), before);
    // Box walls report their face centres.
    near(d.boundary_position(0).unwrap(), Vec3::new(-10., 0., 0.));
    near(d.boundary_position(5).unwrap(), Vec3::new(0., 0., 10.));
    near(d.boundary_position(9).unwrap(), cone.tip);
}

#[test]
fn a_disabled_plane_neither_pushes_nor_reports_and_comes_back() {
    let mut d = bed();
    let plane = d.add_plane(FLOOR).unwrap();
    let id = d.boundary_id(BoundaryKind::Plane(plane)).unwrap();
    d.add_particle(Vec3::new(0., 0., 0.75), Vec3::ZERO).unwrap();
    d.step(0.01).unwrap();
    near(d.boundary_reaction(id).unwrap(), Vec3::new(0., 0., -25.));
    near(d.particle(0).unwrap().velocity, Vec3::new(0., 0., 0.125));
    assert!(d.disable_boundary(id));
    assert_eq!(d.is_boundary_active(id), Some(false));
    assert_eq!(d.boundary_reaction(id), None);
    let v = d.particle(0).unwrap().velocity;
    d.step(0.01).unwrap();
    // No force: the velocity stays.
    near(d.particle(0).unwrap().velocity, v);
    near(d.plane_forces()[plane], Vec3::ZERO);
    assert!(d.enable_boundary(id));
    assert_eq!(d.is_boundary_active(id), Some(true));
    d.step(0.01).unwrap();
    assert!(d.boundary_reaction(id).unwrap().z < 0.);
    let saved = d.checkpoint().unwrap();
    assert!(d.disable_boundary(id));
    let restored = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    assert_eq!(restored.is_boundary_active(id), Some(false));
    assert_ne!(saved, d.checkpoint().unwrap());
    // The device has no switch: it refuses the scene.
    assert_eq!(
        Setup::new(&d).err(),
        Some(DeviceError::Unsupported("disabled boundaries"))
    );
}

#[test]
fn an_untracked_sphere_falls_freely_and_has_no_reaction() {
    for track in [true, false] {
        let mut d = Dem::new(
            1.,
            2.,
            200.,
            0.,
            Vec3::new(0., 0., -1.),
            Vec3::new(-10., -10., -10.),
            Vec3::new(10., 10., 10.),
        )
        .unwrap();
        let ball = d
            .add_sphere(Sphere {
                center: Vec3::new(0., 0., 1.75),
                ..BALL
            })
            .unwrap();
        let id = d.boundary_id(BoundaryKind::Sphere(ball)).unwrap();
        d.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
        d.set_fixed(0, true);
        assert!(d.set_boundary_force_tracking(id, track));
        assert_eq!(d.boundary_force_tracking(id), Some(track));
        d.step(0.01).unwrap();
        // The sphere falls first, then meets the fixed grain: overlap 0.2501 m.
        let overlap: f64 = 0.2501;
        let load = overlap.sqrt() * 200. * overlap;
        if track {
            near(d.boundary_reaction(id).unwrap(), Vec3::new(0., 0., load));
        } else {
            assert_eq!(d.boundary_reaction(id), None);
        }
        d.step(0.01).unwrap();
        let v = d.sphere_velocity(id).unwrap();
        let pushed = if track { 0.01 * load / 4. } else { 0. };
        near(v, Vec3::new(0., 0., -0.02 + pushed));
    }
}

#[test]
fn a_position_function_places_a_plane_with_the_midpoint_velocity() {
    let mut d = bed();
    d.add_plane(FLOOR).unwrap();
    let id = 6;
    let table =
        PositionFunction::table(&[(0., Vec3::new(0., 0., 0.1)), (1., Vec3::new(0., 0., 1.1))])
            .unwrap();
    assert!(d.set_boundary_offset(id, table));
    d.add_particle(Vec3::new(0., 0., 0.85), Vec3::ZERO).unwrap();
    // The first step starts at t = 0: the plane jumps to z = 0.1.
    d.step(0.01).unwrap();
    near(d.planes()[0].position, Vec3::new(0., 0., 0.1));
    near(d.planes()[0].velocity, Vec3::new(0., 0., 10.));
    near(d.boundary_offset(id).unwrap(), Vec3::new(0., 0., 0.11));
    // Overlap 0.25 m: 25 N on the grain.
    near(d.plane_forces()[0], Vec3::new(0., 0., -25.));
    d.step(0.01).unwrap();
    near(d.planes()[0].position, Vec3::new(0., 0., 0.11));
    near(d.planes()[0].velocity, Vec3::new(0., 0., 1.));
    // A failed step leaves the plane and the time unchanged.
    let before = d.checkpoint().unwrap();
    assert_eq!(d.step(-1.), Err(Error::InvalidStep));
    assert_eq!(d.step(f64::MAX), Err(Error::NonFinite));
    assert_eq!(d.checkpoint().unwrap(), before);
    // Tables survive a checkpoint; a closure cannot be stored.
    let mut copy = Dem::from_checkpoint(&before).unwrap();
    for _ in 0..3 {
        d.step(0.01).unwrap();
        copy.step(0.01).unwrap();
    }
    assert_eq!(copy.checkpoint(), d.checkpoint());
    near(copy.planes()[0].position, Vec3::new(0., 0., 0.14));
    let wave = PositionFunction::Function(Arc::new(|t: f64| Vec3::new(t, 0., 0.)));
    assert!(d.set_boundary_offset(id, wave));
    assert_eq!(d.checkpoint(), None);
    d.step(0.01).unwrap();
    assert!((d.planes()[0].position.x - d.time() + 0.01).abs() < 1e-11);
    assert!(d.set_boundary_offset(id, PositionFunction::default()));
    assert!(d.checkpoint().is_some());
}

#[test]
fn position_tables_are_checked_and_clamped() {
    assert!(PositionFunction::table(&[]).is_none());
    assert!(PositionFunction::table(&[(1., Vec3::X), (1., Vec3::Y)]).is_none());
    assert!(PositionFunction::table(&[(1., Vec3::X), (0., Vec3::Y)]).is_none());
    assert!(PositionFunction::table(&[(f64::NAN, Vec3::X)]).is_none());
    assert!(PositionFunction::table(&[(0., Vec3::new(f64::INFINITY, 0., 0.))]).is_none());
    let most: Vec<_> = (0..MAX_POSITION_SAMPLES)
        .map(|k| (k as f64, Vec3::X * k as f64))
        .collect();
    let f = PositionFunction::table(&most).unwrap();
    near(f.offset(2.5), Vec3::X * 2.5);
    near(f.offset(-3.), Vec3::ZERO);
    near(f.offset(1e9), Vec3::X * (MAX_POSITION_SAMPLES - 1) as f64);
    let mut over = most.clone();
    over.push((1e9, Vec3::ZERO));
    assert!(PositionFunction::table(&over).is_none());
    near(PositionFunction::Zero.offset(3.), Vec3::ZERO);
}

#[test]
fn cylinders_and_cones_follow_their_functions_and_spheres_ignore_them() {
    let mut d = bed();
    d.add_cylinder(Cylinder {
        center: Vec3::ZERO,
        radius: 8.,
        outward: false,
        velocity: Vec3::ZERO,
        spin: 0.,
    })
    .unwrap();
    d.add_cone(Cone {
        tip: Vec3::new(0., 0., -5.),
        slope: 1.,
        hmin: -4.,
        hmax: 4.,
        outward: false,
        velocity: Vec3::ZERO,
    })
    .unwrap();
    d.add_sphere(Sphere {
        fixed: true,
        ..BALL
    })
    .unwrap();
    let shift = PositionFunction::table(&[(0., Vec3::new(1., 2., 3.))]).unwrap();
    for id in 6..9 {
        assert!(d.set_boundary_offset(id, shift.clone()));
    }
    d.add_particle(Vec3::ZERO, Vec3::ZERO).unwrap();
    d.step(0.5).unwrap();
    near(d.cylinders()[0].center, Vec3::new(1., 2., 3.));
    near(d.cylinders()[0].velocity, Vec3::new(2., 4., 6.));
    let cone = d.cones()[0];
    near(cone.tip, Vec3::new(1., 2., -2.));
    assert_eq!([cone.hmin, cone.hmax], [-1., 7.]);
    near(d.spheres()[0].center, BALL.center);
    d.step(0.5).unwrap();
    near(d.cylinders()[0].velocity, Vec3::ZERO);
    near(d.cones()[0].tip, Vec3::new(1., 2., -2.));
}

#[test]
fn a_rotating_plane_drags_a_grain_about_its_centre() {
    for quirks in [false, true] {
        let mut d = bed();
        assert!(d.set_friction(Friction {
            coefficient: 1.,
            stiffness: 200.,
            damping: 0.,
        }));
        d.set_compiled_quirks(quirks);
        assert_eq!(d.compiled_quirks(), quirks);
        d.add_plane(FLOOR).unwrap();
        d.add_particle(Vec3::new(2., 0., 0.75), Vec3::ZERO).unwrap();
        // A Y that differs from X after the cut, so that the copy of X
        // into Y shows (omega along Z ignores the Z of the centre).
        let center = Vec3::new(1.5, 3.25, 9.);
        let before = d.checkpoint().unwrap();
        assert!(!d.set_plane_rotation(0, center, Vec3::Z));
        assert!(!d.set_plane_rotation(6, Vec3::new(f64::NAN, 0., 0.), Vec3::Z));
        assert!(!d.set_plane_rotation(6, center, Vec3::new(0., 0., f64::INFINITY)));
        assert_eq!(d.checkpoint().unwrap(), before);
        assert!(d.set_plane_rotation(6, center, Vec3::Z));
        d.step(0.01).unwrap();
        // Surface velocity omega x (contact point - centre). The C++ cuts
        // the centre to whole units and copies its X into Y and Z.
        let c = if quirks {
            Vec3::new(1., 1., 1.)
        } else {
            center
        };
        let surface = Vec3::Z.cross(Vec3::new(2., 0., -0.25) - c);
        // Single-step friction: hertz 0.5 times (200 * 0.01) = 1 per m/s of slip.
        let tangent = surface * 1.;
        near(d.plane_forces()[0], -(Vec3::new(0., 0., 25.) + tangent));
        let copy = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
        assert_eq!(copy.checkpoint(), d.checkpoint());
        assert_eq!(
            Setup::new(&d).err(),
            Some(DeviceError::Unsupported("plane rotation about a centre"))
        );
    }
}

#[test]
fn sphere_state_setters_reject_other_ids() {
    let mut d = bed();
    d.add_plane(FLOOR).unwrap();
    d.add_sphere(BALL).unwrap();
    let before = d.checkpoint().unwrap();
    assert!(!d.set_sphere_position(6, Vec3::X));
    assert!(!d.set_sphere_velocity(6, Vec3::X));
    assert!(!d.set_sphere_position(7, Vec3::new(f64::NAN, 0., 0.)));
    assert!(!d.set_sphere_velocity(7, Vec3::new(0., f64::INFINITY, 0.)));
    assert_eq!(d.sphere_velocity(6), None);
    assert_eq!(d.checkpoint().unwrap(), before);
    assert!(d.set_sphere_position(7, Vec3::new(1., 2., 3.)));
    assert!(d.set_sphere_velocity(7, Vec3::new(4., 5., 6.)));
    near(d.boundary_position(7).unwrap(), Vec3::new(1., 2., 3.));
    near(d.sphere_velocity(7).unwrap(), Vec3::new(4., 5., 6.));
    d.add_particle(Vec3::new(-9., -9., -9.), Vec3::ZERO)
        .unwrap();
    d.step(0.5).unwrap();
    near(d.boundary_position(7).unwrap(), Vec3::new(3., 4.5, 6.));
}

#[test]
fn a_moving_box_carries_its_walls_unless_fixed_or_quirky() {
    for (fixed, quirks) in [(false, false), (true, false), (false, true)] {
        let mut d = Dem::new(
            1.,
            2.,
            200.,
            4.,
            Vec3::ZERO,
            Vec3::new(-10., -10., -10.),
            Vec3::new(10., 10., 10.),
        )
        .unwrap();
        assert!(d.box_fixed());
        d.set_box_fixed(fixed);
        assert_eq!(d.box_fixed(), fixed);
        d.set_compiled_quirks(quirks);
        d.set_box_motion(PositionFunction::table(&[(0., Vec3::ZERO), (1., Vec3::Z)]).unwrap());
        d.add_particle(Vec3::new(0., 0., -9.25), Vec3::ZERO)
            .unwrap();
        d.step(0.01).unwrap();
        let p = *d.particle(0).unwrap();
        d.step(0.01).unwrap();
        let force = d.wall_forces()[4];
        // The floor of the second step sits at -10 + 0.01 and moves up at
        // 1 m/s; damping acts on the speed relative to it.
        let moving = !fixed && !quirks;
        let (floor, speed) = if moving { (-9.99, 1.) } else { (-10., 0.) };
        let overlap = 1. - (p.position.z - floor);
        let load = overlap.sqrt() * (200. * overlap - 4. * 2. * (p.velocity.z - speed));
        near(force, Vec3::new(0., 0., -load));
        if moving {
            near(d.box_center(), Vec3::new(0., 0., 0.01));
            assert_eq!(
                Setup::new(&d).err(),
                Some(DeviceError::Unsupported("box motion"))
            );
        } else {
            near(d.box_center(), Vec3::ZERO);
        }
    }
}

#[test]
fn the_box_centre_moves_the_box_and_its_rest() {
    let mut d = bed();
    let before = d.checkpoint().unwrap();
    assert!(!d.set_box_center(Vec3::new(f64::INFINITY, 0., 0.)));
    assert!(!d.set_box_center(Vec3::new(f64::NAN, 0., 0.)));
    assert_eq!(d.checkpoint().unwrap(), before);
    assert!(d.set_box_center(Vec3::new(1., 2., 3.)));
    near(d.box_center(), Vec3::new(1., 2., 3.));
    near(d.boundary_position(0).unwrap(), Vec3::new(-9., 2., 3.));
    let copy = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    near(copy.box_center(), Vec3::new(1., 2., 3.));
}

#[test]
fn plates_are_refused_as_the_cpp_cannot_initialize_them() {
    let mut d = bed();
    let before = d.checkpoint().unwrap();
    let plate = Plate {
        center: Vec3::ZERO,
        normal: Vec3::Z,
        half_width: 1.,
    };
    assert_eq!(d.add_plate(plate), None);
    assert_eq!(d.boundary_id_count(), 6);
    assert_eq!(d.checkpoint().unwrap(), before);
}
