//! Coefficients of the pair, wall and mesh surfaces of `ChSystemDem` and
//! `ChSystemDemMesh` (`SetKn_*`, `SetGn_*`, `SetKt_*`, `SetGt_*`,
//! `SetStaticFrictionCoeff_*`, `SetSpinningCoeff_*`), the mesh material and
//! the mesh adhesion, with closed-form forces after one step (tolerance
//! 1e-12).
use chrono_rs::{
    dem::{
        device::{DeviceError, Setup},
        Dem, Friction, Material, Mesh, Surface, SurfaceCoefficients,
    },
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::sync::Arc;

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-12, "{a:?} != {b:?}");
}

fn world() -> Dem {
    Dem::new(
        1.,
        2.,
        100.,
        0.,
        Vec3::ZERO,
        Vec3::new(-10., -10., 0.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap()
}

fn plate() -> Mesh {
    let v = vec![
        Vec3::new(-4., -4., 5.),
        Vec3::new(4., -4., 5.),
        Vec3::new(-4., 4., 5.),
        Vec3::new(4., 4., 5.),
    ];
    Mesh {
        surface: Arc::new(TriangleMesh::new(v, vec![[0, 1, 2], [1, 3, 2]]).unwrap()),
        frame: Frame::IDENTITY,
        mass: 1e9,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }
}

fn coefficients(kn: f64, gn: f64) -> SurfaceCoefficients {
    SurfaceCoefficients {
        normal_stiffness: kn,
        normal_damping: gn,
        friction: 0.,
        tangential_stiffness: 0.,
        tangential_damping: 0.,
        spinning: 0.,
    }
}

#[test]
fn each_surface_uses_its_own_normal_law() {
    let mut d = world();
    // Defaults: every surface shares the stiffness of Dem::new.
    for s in [Surface::Pair, Surface::Wall, Surface::Mesh] {
        assert_eq!(d.surface_coefficients(s), coefficients(100., 0.));
    }
    assert!(d.set_surface_coefficients(Surface::Pair, coefficients(400., 0.)));
    assert!(d.set_surface_coefficients(Surface::Wall, coefficients(900., 0.)));
    assert!(d.set_surface_coefficients(Surface::Mesh, coefficients(1600., 0.)));
    // A pair 1.5 m apart, a grain 0.75 m above the floor and one 0.75 m
    // above the plate at z = 5; each overlap gives F = k delta sqrt(delta/R).
    d.add_particle(Vec3::new(-6., 0., 3.), Vec3::ZERO).unwrap();
    d.add_particle(Vec3::new(-4.5, 0., 3.), Vec3::ZERO).unwrap();
    d.add_particle(Vec3::new(6., 0., 0.75), Vec3::ZERO).unwrap();
    d.add_particle(Vec3::new(-2., -2., 5.75), Vec3::ZERO)
        .unwrap();
    d.add_mesh(plate()).unwrap();
    d.step(0.01).unwrap();
    let hertz = |k: f64, delta: f64, r: f64| k * delta * (delta / r).sqrt();
    // The Hertz factor uses the grain radius for pairs too.
    let pair = hertz(400., 0.5, 1.);
    near(
        d.particle(1).unwrap().velocity,
        Vec3::X * (pair * 0.01 / 2.),
    );
    let wall = hertz(900., 0.25, 1.);
    near(
        d.particle(2).unwrap().velocity,
        Vec3::Z * (wall * 0.01 / 2.),
    );
    near(d.wall_forces()[4], -Vec3::Z * wall);
    let mesh = hertz(1600., 0.25, 1.);
    near(d.mesh_forces()[0], -Vec3::Z * mesh);
}

#[test]
fn invalid_coefficients_leave_the_state_unchanged() {
    let mut d = world();
    let before = d.checkpoint().unwrap();
    for bad in [
        coefficients(0., 0.),
        coefficients(-1., 0.),
        coefficients(1., -1.),
        coefficients(f64::NAN, 0.),
        SurfaceCoefficients {
            spinning: f64::INFINITY,
            ..coefficients(1., 0.)
        },
    ] {
        assert!(!d.set_surface_coefficients(Surface::Wall, bad));
    }
    // Multi-step friction needs tangential stiffness.
    assert!(d.set_multi_step_friction(Friction {
        coefficient: 0.5,
        stiffness: 10.,
        damping: 0.,
    }));
    let before_multi = d.checkpoint().unwrap();
    let no_spring = SurfaceCoefficients {
        friction: 0.5,
        ..coefficients(1., 0.)
    };
    assert!(!d.set_surface_coefficients(Surface::Pair, no_spring));
    assert_eq!(d.checkpoint().unwrap(), before_multi);
    assert_ne!(before, before_multi);
    // The material-based law refuses coefficients and clears them.
    let steel = Material {
        young: 1e5,
        poisson: 0.3,
        restitution: 0.5,
    };
    let mut m = Dem::from_materials(
        1.,
        2.,
        steel,
        steel,
        0.,
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::new(9., 9., 9.),
    )
    .unwrap();
    assert!(!m.set_surface_coefficients(Surface::Pair, coefficients(1., 0.)));
    assert!(d.set_surface_coefficients(Surface::Mesh, coefficients(5., 0.)));
    assert!(d.set_materials(steel, steel, 0.));
    assert_eq!(d.surface_coefficients(Surface::Mesh).normal_stiffness, 100.);
}

#[test]
fn friction_differs_per_surface_and_set_friction_resets_it() {
    let mut d = world();
    // The grain slides on the floor at 1 m/s under 2 g of load.
    d.add_particle(Vec3::new(0., 0., 0.75), Vec3::X).unwrap();
    assert!(d.set_friction(Friction {
        coefficient: 0.5,
        stiffness: 1e6,
        damping: 0.,
    }));
    let sliding = SurfaceCoefficients {
        friction: 0.2,
        tangential_stiffness: 1e6,
        ..coefficients(100., 0.)
    };
    assert!(d.set_surface_coefficients(Surface::Wall, sliding));
    assert_eq!(d.surface_coefficients(Surface::Pair).friction, 0.5);
    let mut uniform = d.clone();
    assert!(uniform.set_friction(Friction {
        coefficient: 0.5,
        stiffness: 1e6,
        damping: 0.,
    }));
    assert_eq!(uniform.surface_coefficients(Surface::Wall).friction, 0.5);
    d.step(0.01).unwrap();
    uniform.step(0.01).unwrap();
    // Coulomb limit mu N with N = 100 * 0.25 * 0.5 = 12.5 N.
    let load = 100. * 0.25 * 0.5;
    near(d.wall_forces()[4], Vec3::new(0.2 * load, 0., -load));
    near(uniform.wall_forces()[4], Vec3::new(0.5 * load, 0., -load));
}

#[test]
fn mesh_material_and_adhesion_apply_to_mesh_contacts_only() {
    let soft = Material {
        young: 1e4,
        poisson: 0.,
        restitution: 1.,
    };
    let hard = Material { young: 4e4, ..soft };
    let mut d = Dem::from_materials(
        1.,
        2.,
        soft,
        soft,
        0.,
        Vec3::new(0., 0., -1.),
        Vec3::new(-10., -10., 0.),
        Vec3::new(10., 10., 10.),
    )
    .unwrap();
    d.add_particle(Vec3::new(-2., -2., 5.75), Vec3::ZERO)
        .unwrap();
    d.add_mesh(plate()).unwrap();
    let mut same = d.clone();
    assert!(d.set_mesh_material(Some(hard)));
    assert!(!d.set_mesh_material(Some(Material {
        poisson: 0.5,
        ..hard
    })));
    assert_eq!(d.mesh_material(), Some(hard));
    d.step(0.01).unwrap();
    same.step(0.01).unwrap();
    // E* = 1/(1/E1 + 1/E2): 5000 Pa with the soft mesh, 8000 Pa with the
    // hard one; F = 4/3 E* sqrt(R) delta^1.5 at restitution one.
    let f = |e: f64| 4. / 3. * e * 0.25_f64.powf(1.5);
    near(same.mesh_forces()[0], -Vec3::Z * f(5000.));
    near(d.mesh_forces()[0], -Vec3::Z * f(8000.));
    // Adhesion of the mesh: the ratio times the grain weight (2 N).
    let mut sticky = same.clone();
    assert!(sticky.set_mesh_adhesion(Some(0.5)));
    assert!(!sticky.set_mesh_adhesion(Some(-1.)));
    assert_eq!(sticky.mesh_adhesion(), Some(0.5));
    let before = sticky.mesh_forces()[0];
    sticky.step(0.01).unwrap();
    same.step(0.01).unwrap();
    near(
        sticky.mesh_forces()[0] - same.mesh_forces()[0],
        Vec3::Z * 1.,
    );
    assert_ne!(before, Vec3::ZERO);
    // Coefficient laws have no mesh material.
    assert!(!world().set_mesh_material(Some(hard)));
    // EnableMeshCollision(false): the grain falls through the plate.
    let mut off = same.clone();
    assert!(off.mesh_collision());
    off.set_mesh_collision(false);
    assert!(!off.mesh_collision());
    let bytes = off.checkpoint().unwrap();
    assert!(!Dem::from_checkpoint(&bytes).unwrap().mesh_collision());
    assert_eq!(
        Setup::new(&off).err(),
        Some(DeviceError::Unsupported("disabled mesh collision"))
    );
    off.step(0.01).unwrap();
    assert_eq!(off.mesh_forces()[0], Vec3::ZERO);
    off.set_mesh_collision(true);
    off.step(0.01).unwrap();
    assert_ne!(off.mesh_forces()[0], Vec3::ZERO);
}

#[test]
fn surfaces_survive_checkpoints_and_are_refused_by_the_device() {
    let mut d = world();
    d.add_particle(Vec3::new(0., 0., 0.75), Vec3::X).unwrap();
    assert!(d.set_surface_coefficients(
        Surface::Wall,
        SurfaceCoefficients {
            spinning: 0.25,
            ..coefficients(300., 1.)
        }
    ));
    assert!(d.set_mesh_adhesion(Some(0.1)));
    let bytes = d.checkpoint().unwrap();
    let back = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(back.checkpoint().unwrap(), bytes);
    assert_eq!(back.surface_coefficients(Surface::Wall).spinning, 0.25);
    assert_eq!(back.mesh_adhesion(), Some(0.1));
    assert_eq!(
        Setup::new(&d).err(),
        Some(DeviceError::Unsupported(
            "coefficients set apart per surface"
        ))
    );
    let mut m = world();
    assert!(m.set_mesh_adhesion(Some(0.1)));
    m.add_particle(Vec3::new(0., 0., 5.), Vec3::ZERO).unwrap();
    assert_eq!(
        Setup::new(&m).err(),
        Some(DeviceError::Unsupported("a mesh material or mesh adhesion"))
    );
}
