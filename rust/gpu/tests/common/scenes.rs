//! The granular scenes of rust/tests/webgpu.cjs as CPU solvers.
use chrono_rs::{
    dem::{Cone, Cylinder, Dem, Friction, Integrator, Material, Mesh, Plane, Sphere},
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::sync::Arc;

pub const RADIUS: f64 = 0.125;
/// Distance of a grain center from a wall at an overlap of 1/32 m.
pub const GAP: f64 = 0.09375;
pub const PAIR: f64 = 0.109375;
pub const DT: f64 = 1. / 128.;

pub struct Scene {
    pub name: &'static str,
    pub cpu: Dem,
    pub dt: f64,
    /// Steps between comparisons.
    pub batches: &'static [usize],
    /// Absolute f32 tolerance of positions (m), velocities (m/s) and spins.
    pub state: f64,
    /// Absolute f32 tolerance of loads (N and N m).
    pub load: f64,
}

pub const fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

pub fn solver(stiffness: f64, damping: f64, gravity: Vec3) -> Dem {
    let (min, max) = (v(-2., -2., 0.), v(2., 2., 3.));
    Dem::new(RADIUS, 0.5, stiffness, damping, gravity, min, max).unwrap()
}

/// Add a grain and return the solver, which keeps a scene in one expression.
pub fn grain(mut d: Dem, position: Vec3, velocity: Vec3, spin: Vec3, fixed: bool) -> Dem {
    let id = d.add_particle(position, velocity).unwrap();
    assert!(d.set_angular_velocity(id, spin) && d.set_fixed(id, fixed));
    d
}

fn at(d: Dem, position: Vec3) -> Dem {
    grain(d, position, Vec3::ZERO, Vec3::ZERO, false)
}

fn pinned(d: Dem, position: Vec3) -> Dem {
    grain(d, position, Vec3::ZERO, Vec3::ZERO, true)
}

fn slide(mut d: Dem, coefficient: f64, stiffness: f64, damping: f64, multi: bool) -> Dem {
    let friction = Friction {
        coefficient,
        stiffness,
        damping,
    };
    assert!(if multi {
        d.set_multi_step_friction(friction)
    } else {
        d.set_friction(friction)
    });
    d
}

pub fn plate(motion: Vec3) -> Mesh {
    let corners = vec![
        v(0., 0., 0.),
        v(0.5, 0., 0.),
        v(0.5, 0.5, 0.),
        v(0., 0.5, 0.),
    ];
    Mesh {
        surface: Arc::new(TriangleMesh::new(corners, vec![[0, 1, 2], [0, 2, 3]]).unwrap()),
        mass: 1.5,
        frame: Frame {
            position: Vec3::Z,
            rotation: Quat::IDENTITY,
        },
        velocity: motion,
        angular_velocity: Vec3::ZERO,
    }
}

const SOFT: Material = Material {
    young: 2e5,
    poisson: 0.25,
    restitution: 0.8,
};
const HARD: Material = Material {
    young: 8e5,
    poisson: 0.3,
    restitution: 0.6,
};

fn material(coefficient: f64, gravity: Vec3) -> Dem {
    let mut d = solver(1., 0., gravity);
    assert!(d.set_materials(SOFT, HARD, coefficient));
    d
}

pub fn bed() -> Scene {
    let mut cpu = solver(2000., 7., -9.81 * Vec3::Z);
    for i in 0..81u32 {
        let (x, y) = (f64::from(i % 9) - 4., f64::from(i / 9) - 4.);
        let speed = if i % 2 == 1 { 0.1 } else { -0.1 };
        cpu = grain(
            cpu,
            v(x * 0.24, y * 0.25, 0.12),
            speed * Vec3::X,
            Vec3::ZERO,
            false,
        );
    }
    Scene {
        name: "bed",
        cpu,
        dt: 0.0005,
        batches: &[1, 8, 15],
        state: 1e-4,
        load: 5e-3,
    }
}

/// Six grains with pair, floor and ceiling contacts, below and at the
/// Coulomb limit. Two of them only touch.
fn contacts(name: &'static str, rolling: bool, sliding: Option<f64>, attraction: bool) -> Scene {
    let gravity = if attraction {
        v(3., -4., -12.)
    } else {
        Vec3::ZERO
    };
    let mut d = solver(2000., 7., gravity);
    if let Some(coefficient) = sliding {
        d = slide(d, coefficient, 1200., 16., false);
    }
    assert!(!rolling || d.set_rolling_resistance(0.04, 0.07));
    assert!(!attraction || d.set_attraction(6., 8.));
    d = grain(d, v(-PAIR, 0., 1.), Vec3::ZERO, v(3., 0., 2.), false);
    d = grain(d, v(PAIR, 0., 1.), Vec3::ZERO, Vec3::Z, false);
    d = grain(d, v(1., 0., GAP), Vec3::X, v(0., 2., 3.), false);
    // The surface speed stays below the rolling threshold of 10⁻⁴ m/s.
    d = grain(d, v(-1., 1., GAP), Vec3::ZERO, v(0., 1. / 1024., 3.), false);
    d = at(d, v(1., 0., 3. - GAP));
    d = at(
        at(d, v(-1. - RADIUS, 0., RADIUS)),
        v(-1. + RADIUS, 0., RADIUS),
    );
    Scene {
        name,
        cpu: d,
        dt: 0.001,
        batches: &[1],
        state: 1e-5,
        load: 1e-4,
    }
}

/// One grain leaves the floor after one step at the Coulomb limit.
pub fn impact(integrator: Integrator) -> Dem {
    let mut d = slide(solver(2048., 0., Vec3::ZERO), 1. / 16., 128., 32., false);
    d.set_integrator(integrator);
    grain(d, v(0., 0., GAP), v(1., 0., 5.), Vec3::ZERO, false)
}

fn history(multi: bool) -> Scene {
    let mut d = slide(solver(2000., 7., Vec3::ZERO), 0.6, 1200., 2., multi);
    d = grain(d, v(-PAIR, 0., 1.), Vec3::ZERO, 2. * Vec3::Z, false);
    d = at(d, v(PAIR, 0., 1.));
    d = grain(d, v(1., 0., GAP), 0.25 * Vec3::X, Vec3::ZERO, false);
    Scene {
        name: if multi { "multi-step" } else { "single-step" },
        cpu: d,
        dt: 0.0005,
        batches: &[1, 3, 4, 2],
        state: 1e-5,
        load: 1e-4,
    }
}

/// Fixed grains in three workgroups and on every wall next to a free one.
fn fixed() -> Scene {
    let (min, max) = (v(-8., -8., 0.), v(8., 8., 8.));
    let d = Dem::new(RADIUS, 0.5, 2048., 0., Vec3::ZERO, min, max).unwrap();
    let mut d = slide(d, 1. / 16., 128., 32., false);
    for i in 0..129u32 {
        let (x, y) = (f64::from(i % 13) - 6., f64::from(i / 13) - 5.);
        d = grain(d, v(x, y, GAP), Vec3::X, 2. * Vec3::Y, true);
    }
    let edge = 8. - GAP;
    for (x, y, z) in [
        (-edge, 0., 4.),
        (edge, 0., 4.),
        (0., -edge, 4.),
        (0., edge, 4.),
        (0., 0., edge),
    ] {
        d = pinned(d, v(x, y, z));
    }
    d = grain(
        d,
        v(1.1, -2.2, 3.3),
        v(0.2, 0.3, 0.4),
        v(1.2, 1.3, 1.4),
        true,
    );
    d = grain(d, v(0., 0., 3.), Vec3::ZERO, 2. * Vec3::Z, true);
    d = at(d, v(2. * PAIR, 0., 3.));
    Scene {
        name: "fixed",
        cpu: d,
        dt: DT,
        batches: &[1, 3],
        state: 1e-5,
        load: 1e-2,
    }
}

fn planes() -> Scene {
    let mut d = slide(solver(2048., 0., Vec3::ZERO), 0.6, 128., 0., true);
    let tilted = v(0., -3., 4.);
    for (position, normal, velocity, spin) in [
        (Vec3::Z, 2. * Vec3::Z, 0.125 * Vec3::Z, 1.),
        (v(0., 1.75, 1.6328125), tilted, Vec3::ZERO, 0.),
    ] {
        d.add_plane(Plane {
            position,
            normal,
            velocity,
            spin,
        })
        .unwrap();
    }
    for position in [v(0.5, 0., 1. + GAP), v(1., 0., 1. + GAP), v(0., 1.75, 1.75)] {
        d = pinned(d, position);
    }
    // Crosses the ceiling in the oversized step.
    d = grain(d, v(0., -1., 2.), Vec3::Z, Vec3::ZERO, false);
    Scene {
        name: "planes",
        cpu: d,
        dt: DT,
        batches: &[1, 3, 2],
        state: 1e-5,
        load: 5e-4,
    }
}

fn curved() -> Scene {
    let mut d = slide(solver(2048., 8., Vec3::ZERO), 0.6, 128., 0., true);
    let up = 0.125 * Vec3::Z;
    d.add_plane(Plane {
        position: (1. - GAP) * Vec3::Z,
        normal: Vec3::Z,
        velocity: up,
        spin: 0.,
    })
    .unwrap();
    d.add_cylinder(Cylinder {
        center: Vec3::Z,
        radius: 1.,
        outward: false,
        velocity: v(-0.125, 0., 0.125),
        spin: 0.5,
    })
    .unwrap();
    for (z, slope, hmin, hmax, outward) in [
        (1.3203125, 0.75, 1.5, 2.25, false),
        (2.6796875, -0.75, 2., 2.5, true),
    ] {
        d.add_cone(Cone {
            tip: z * Vec3::Z,
            slope,
            hmin,
            hmax,
            outward,
            velocity: if outward { -up } else { up },
        })
        .unwrap();
    }
    d = pinned(pinned(d, v(1. - GAP, 0., 1.)), v(0., 0.75, 2.));
    d = grain(d, v(0., -1.5, 2.75), Vec3::Z, Vec3::ZERO, false);
    Scene {
        name: "curved",
        cpu: d,
        dt: DT,
        batches: &[1, 2, 4],
        state: 1e-5,
        load: 1e-3,
    }
}

/// Contacts of a free sphere in three workgroups, next to each other shape.
pub fn sphere() -> Scene {
    let mut d = slide(solver(2048., 8., -8. * Vec3::Z), 0.6, 128., 0., true);
    assert!(d.set_rolling_resistance(1. / 256., 1. / 1024.));
    d.add_plane(Plane {
        position: (1. - GAP) * Vec3::Z,
        normal: Vec3::Z,
        velocity: 0.125 * Vec3::Z,
        spin: 0.,
    })
    .unwrap();
    d.add_cylinder(Cylinder {
        center: Vec3::ZERO,
        radius: 1.,
        outward: false,
        velocity: Vec3::ZERO,
        spin: 0.5,
    })
    .unwrap();
    d.add_cone(Cone {
        tip: 0.25 * Vec3::Z,
        slope: 0.75,
        hmin: 0.8,
        hmax: 1.2,
        outward: false,
        velocity: Vec3::ZERO,
    })
    .unwrap();
    d.add_sphere(Sphere {
        center: v(0.5 - DT * 0.125, 0., 1.),
        radius: 0.375,
        mass: 4.,
        velocity: v(0.125, 0., 8. * DT),
        angular_velocity: Vec3::Z,
        outward: false,
        fixed: false,
    })
    .unwrap();
    for i in 0..129u32 {
        let offset = match i {
            0 => v(0.4375, 0., 0.),
            64 => v(0., 0.4375, 0.),
            128 => v(-0.4375, 0., 0.),
            _ => {
                let (x, y) = (f64::from(i % 13) - 6., f64::from(i / 13) - 5.);
                d = pinned(d, v(x / 4., y / 4., 2.5));
                continue;
            }
        };
        let position = v(0.5, 0., 1.) + offset;
        d = grain(d, position, 0.125 * Vec3::X, Vec3::ZERO, true);
    }
    d = at(d, v(0., 0., 2.));
    Scene {
        name: "sphere",
        cpu: d,
        dt: DT,
        batches: &[1, 1, 3, 4],
        state: 1e-4,
        load: 1e-3,
    }
}

/// Two faces of a moving plate share one shear spring. The same grain also
/// touches a plane, a cylinder, a cone and a sphere.
pub fn mixed(by_material: bool) -> Scene {
    let mut d = if by_material {
        material(0.8, Vec3::ZERO)
    } else {
        slide(solver(2048., 8., Vec3::ZERO), 0.8, 128., 0., true)
    };
    d.add_plane(Plane {
        position: Vec3::Z,
        normal: Vec3::Z,
        velocity: Vec3::ZERO,
        spin: 0.,
    })
    .unwrap();
    d.add_cylinder(Cylinder {
        center: v(0.125 - 1. + GAP, 0.125, 1.),
        radius: 1.,
        outward: false,
        velocity: Vec3::ZERO,
        spin: 0.5,
    })
    .unwrap();
    d.add_cone(Cone {
        tip: v(-0.875, 0.125, 0.25),
        slope: 0.75,
        hmin: 0.75,
        hmax: 1.5,
        outward: false,
        velocity: Vec3::ZERO,
    })
    .unwrap();
    d.add_sphere(Sphere {
        center: v(0.125, 0.125 + 0.5 - 1. / 32., 1. + GAP),
        radius: 0.375,
        mass: 1.5,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
        outward: false,
        fixed: true,
    })
    .unwrap();
    d.add_mesh(plate(v(0.5, 0., 0.125))).unwrap();
    d = pinned(d, v(0.125, 0.125, 1. + GAP));
    d = grain(d, v(-1.5, -1.5, 2.), Vec3::Z, Vec3::ZERO, false);
    Scene {
        name: if by_material {
            "mixed material"
        } else {
            "mixed"
        },
        cpu: d,
        dt: 1. / 4096.,
        batches: &[1, 2, 4],
        state: 1e-5,
        load: if by_material { 2e-3 } else { 1e-3 },
    }
}

fn materials(attraction: bool) -> Scene {
    let mut d = material(
        0.6,
        if attraction {
            v(3., -4., -12.)
        } else {
            Vec3::ZERO
        },
    );
    assert!(!attraction || d.set_attraction(6., 8.));
    d = grain(d, v(-PAIR, 0., 1.), Vec3::ZERO, 2. * Vec3::Z, false);
    d = at(d, v(PAIR, 0., 1.));
    d = grain(d, v(1., 0., GAP), 0.25 * Vec3::X, Vec3::ZERO, false);
    Scene {
        name: if attraction {
            "adhesive material"
        } else {
            "material"
        },
        cpu: d,
        dt: 0.0001,
        batches: &[1, 3, 5],
        state: 1e-4,
        load: 5e-3,
    }
}

fn rebound() -> Scene {
    let mut d = solver(1., 0., Vec3::ZERO);
    assert!(d.set_materials(SOFT, SOFT, 0.));
    d = grain(d, v(-RADIUS, 0., 1.), 0.5 * Vec3::X, Vec3::ZERO, false);
    d = grain(d, v(RADIUS, 0., 1.), -0.5 * Vec3::X, Vec3::ZERO, false);
    d = grain(d, v(1., 0., RADIUS), -Vec3::Z, Vec3::ZERO, false);
    Scene {
        name: "rebound",
        cpu: d,
        dt: 0.00025,
        batches: &[256],
        state: 5e-4,
        load: 1e-3,
    }
}

pub fn all() -> Vec<Scene> {
    let mut scenes = vec![
        bed(),
        contacts("frictionless", false, None, false),
        contacts("sliding", false, Some(0.5), false),
        contacts("rolling", true, None, false),
        contacts("rolling and sliding", true, Some(0.5), false),
        contacts("attraction", true, Some(0.01), true),
        history(false),
        history(true),
        fixed(),
        planes(),
        curved(),
        sphere(),
        mixed(false),
        mixed(true),
        materials(false),
        materials(true),
        rebound(),
    ];
    for (name, integrator) in [
        ("centered difference", Integrator::CenteredDifference),
        ("forward Euler", Integrator::ForwardEuler),
        ("extended Taylor", Integrator::ExtendedTaylor),
        ("Chung", Integrator::Chung),
    ] {
        scenes.push(Scene {
            name,
            cpu: impact(integrator),
            dt: DT,
            batches: &[1, 1],
            state: 1e-5,
            load: 1e-4,
        });
    }
    scenes
}
