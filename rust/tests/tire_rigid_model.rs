//! RigidTire: parameter files, the shape given to the spindle, rejection of
//! invalid input and the resting height on a floor. The tire has no force law:
//! the contact solver produces the load.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    wheel::{RigidTire, WheelSpec},
};
use std::f64::consts::FRAC_PI_2;

const WHEEL: &str = include_str!("../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");
const CYLINDER: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_RigidTire.json");
const MESH: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_RigidMeshTire.json");

/// A closed 12-sided prism with the tire radius and width and the axis along Y.
/// The crate package holds no tire mesh, and these tests do not depend on the
/// shape of the tread.
fn tire_obj() -> String {
    let mut text = String::new();
    for side in [-0.127, 0.127] {
        for i in 0..12 {
            let a = f64::from(i) * std::f64::consts::TAU / 12.;
            text += &format!("v {} {side} {}\n", 0.4699 * a.cos(), 0.4699 * a.sin());
        }
    }
    text += "v 0 -0.127 0\nv 0 0.127 0\n";
    for i in 1..=12 {
        let j = i % 12 + 1;
        text += &format!("f {i} {j} {}\nf {j} {} {}\n", j + 12, j + 12, i + 12);
        text += &format!("f 25 {j} {i}\nf 26 {} {}\n", i + 12, j + 12);
    }
    text
}

fn tire(quirks: bool) -> RigidTire {
    let (mut t, mesh) = RigidTire::from_json(CYLINDER, |_| None).unwrap();
    assert!(mesh.is_none());
    t.compiled_quirks = quirks;
    t
}

fn floor(world: &mut System) {
    let floor = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(20., 20., 1.)).unwrap();
    let id = world.add_body(floor);
    world.body_mut(id).unwrap().fixed = true;
}

#[test]
fn parameter_files() {
    let t = tire(false);
    assert_eq!((t.mass, t.radius, t.width), (37.6, 0.467, 0.254));
    assert_eq!(t.inertia, Vec3::new(3.84, 6.69, 3.84));
    assert_eq!(t.material.friction, Some(0.9));
    assert_eq!(t.material.restitution, Some(0.1));
    assert_eq!(
        (t.material.stiffness, t.material.damping),
        (Some(2e5), Some(40.))
    );
    assert_eq!((t.hertz.young, t.hertz.poisson), (2e7, 0.3));
    assert_eq!((t.smc.kt, t.smc.gt), (2e5, 20.));
    let mut asked = None;
    let (m, mesh) = RigidTire::from_json(MESH, |name| {
        asked = Some(name.to_owned());
        Some(tire_obj())
    })
    .unwrap();
    assert_eq!(asked.as_deref(), Some("hmmwv/hmmwv_tire_fine.obj"));
    assert_eq!(m.sweep_radius, 0.005);
    assert!(mesh.is_some());
    // A missing mesh file, a wrong template and bad coefficients are rejected.
    assert!(RigidTire::from_json(MESH, |_| None).is_none());
    for bad in [
        CYLINDER.replace("\"RigidTire\"", "\"TMeasyTire\""),
        CYLINDER.replace("0.467", "0"),
        CYLINDER.replace("0.9,", "-1,"),
        CYLINDER.replace("0.1,", "2,"),
        CYLINDER.replace("0.3", "0.5"),
    ] {
        assert!(RigidTire::from_json(&bad, |_| None).is_none(), "{bad}");
    }
}

#[test]
fn mounting_gives_the_spindle_the_shape() {
    for quirks in [false, true] {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.set_spring_damper();
        let spindle = world.add_body(Body::new(10., Vec3::new(0., 0., 1.)).unwrap());
        let rim = WheelSpec::from_json(WHEEL).unwrap();
        let rim_mass = rim.mass;
        let id = world
            .add_rigid_wheel(spindle, rim, 0.1, tire(quirks), None)
            .unwrap();
        assert_eq!(
            world.rigid_tire(id).map(|t| t.compiled_quirks),
            Some(quirks)
        );
        let body = &world.bodies()[spindle];
        assert!((body.mass() - (10. + rim_mass + 37.6)).abs() < 1e-12);
        let cylinder = body.cylinder.unwrap();
        assert_eq!((cylinder.radius(), cylinder.height()), (0.467, 0.254));
        let center = if quirks {
            Vec3::new(0., 0., 0.1)
        } else {
            Vec3::new(0., 0.1, 0.)
        };
        assert_eq!(body.reference_to_com.position, center);
        let turn = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        assert_eq!(body.reference_to_com.rotation, turn);
        assert_eq!(body.family, 1);
        assert_eq!(body.material.friction, Some(0.9));
        // The tire applies no force of its own.
        let state = world.wheel_state(id).unwrap();
        assert_eq!(
            (state.force, state.moment, state.depth),
            (Vec3::ZERO, Vec3::ZERO, 0.)
        );
        let saved = world.checkpoint().unwrap();
        let again = System::from_checkpoint(&saved).unwrap();
        assert_eq!(again.checkpoint().unwrap(), saved);
        assert_eq!(again.rigid_tire(id), world.rigid_tire(id));
        assert_eq!(again.bodies()[spindle].cylinder, body.cylinder);
        assert_eq!(
            again.bodies()[spindle].reference_to_com,
            body.reference_to_com
        );
    }
}

#[test]
fn mesh_tire_moves_with_the_offset() {
    let (t, mesh) = RigidTire::from_json(MESH, |_| Some(tire_obj())).unwrap();
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    for (offset, moved) in [(0.0005, false), (0.1, true)] {
        let mut world = System::new(Vec3::ZERO);
        world.set_spring_damper();
        let spindle = world.add_body(Body::new(10., Vec3::Z).unwrap());
        world
            .add_rigid_wheel(spindle, rim, offset, t.clone(), mesh.clone())
            .unwrap();
        let body = &world.bodies()[spindle];
        assert!(body.cylinder.is_none() && body.mesh.is_some());
        assert_eq!(body.mesh_sweep_radius, 0.005);
        let shift = body.reference_to_com.position;
        assert_eq!(
            shift,
            if moved {
                Vec3::new(0., offset, 0.)
            } else {
                Vec3::ZERO
            }
        );
    }
}

#[test]
fn invalid_mounts_leave_the_system_unchanged() {
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.set_spring_damper();
    let spindle = world.add_body(Body::new(10., Vec3::Z).unwrap());
    let mut shaped = Body::cylinder(1., Vec3::ZERO, 0.1, 0.1).unwrap();
    shaped.fixed = true;
    let other = world.add_body(shaped);
    let before = world.checkpoint().unwrap();
    // A spindle with a shape, a bad offset, a bad handle and a bad tire.
    assert!(world
        .add_rigid_wheel(other, rim, 0., tire(false), None)
        .is_none());
    assert!(world
        .add_rigid_wheel(spindle, rim, f64::NAN, tire(false), None)
        .is_none());
    assert!(world
        .add_rigid_wheel(9, rim, 0., tire(false), None)
        .is_none());
    let mut bad = tire(false);
    bad.radius = -1.;
    assert!(world.add_rigid_wheel(spindle, rim, 0., bad, None).is_none());
    // A mesh needs a Contact Mesh tire, the sweep radius cannot be negative.
    let mut bad = tire(false);
    bad.sweep_radius = -1.;
    assert!(world.add_rigid_wheel(spindle, rim, 0., bad, None).is_none());
    assert_eq!(world.checkpoint().unwrap(), before);
    // A second tire on the same spindle is rejected, because the shape is taken.
    world
        .add_rigid_wheel(spindle, rim, 0., tire(false), None)
        .unwrap();
    let mounted = world.checkpoint().unwrap();
    assert!(world
        .add_rigid_wheel(spindle, rim, 0., tire(false), None)
        .is_none());
    assert_eq!(world.checkpoint().unwrap(), mounted);
}

// The cylinder touches the floor with its rim and the axle horizontal. The
// documented placement keeps the wheel center on the spindle axle, so the
// spindle touches the floor at the tire radius. The compiled placement lifts the
// cylinder by the offset along Z, so the spindle touches that far lower.
#[test]
fn touches_the_floor_at_the_tire_radius() {
    let rim = WheelSpec::from_json(WHEEL).unwrap();
    for (quirks, touch) in [(false, 0.467), (true, 0.467 - 0.1)] {
        for (lift, hit) in [(-0.001, true), (0.001, false)] {
            let mut world = System::new(Vec3::new(0., 0., -9.81));
            world.set_spring_damper();
            floor(&mut world);
            let spindle = world.add_body(Body::new(10., Vec3::new(0., 0., touch + lift)).unwrap());
            world
                .add_rigid_wheel(spindle, rim, 0.1, tire(quirks), None)
                .unwrap();
            let hits = world.contacts().unwrap();
            // Both rim edges touch, at the two ends of the tread.
            assert_eq!(
                hits.len(),
                2 * usize::from(hit),
                "{quirks} {lift}: {hits:?}"
            );
            for h in hits {
                assert!(
                    (h.contact.depth.abs() - 0.001).abs() < 1e-9,
                    "{quirks}: {hits:?}"
                );
            }
        }
    }
}

/// Chrono's reader has single precision, and the contact mesh leaves out the triangles without area, which the tire
/// files of the Gator have.
#[test]
fn a_contact_mesh_is_read_as_chrono_reads_it() {
    let text = format!("{}v 0.1 0.2 0.3\nf 1 1 2\n", tire_obj());
    let (_, plain) = RigidTire::from_json(MESH, |_| Some(tire_obj())).unwrap();
    let (_, mesh) = RigidTire::from_json(MESH, |_| Some(text)).unwrap();
    let (plain, mesh) = (plain.unwrap(), mesh.unwrap());
    assert_eq!(mesh.faces(), plain.faces());
    let single = |x: f64| f64::from(x as f32);
    assert_eq!(mesh.vertices()[0].x, single(0.4699));
    assert_eq!(
        mesh.vertices()[26],
        Vec3::new(single(0.1), single(0.2), single(0.3))
    );
}
