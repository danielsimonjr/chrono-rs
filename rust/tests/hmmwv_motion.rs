// Both HMMWV wrappers with two custom chassis materials and fixed obstacles.
// See src/tests/rust/hmmwv-motion.sh for the reference and variant bits.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterialData, ContactMethod},
        Body, CompiledQuirks,
    },
    utils::body_geometry::{BodyGeometry, SphereShape},
    vehicle_core::DriverCommands,
    vehicle_models::wrapper::{TireKind, VehicleModel},
};

#[test]
fn complete_wrappers_respond_to_a_custom_chassis_contact() {
    let rows: Vec<Vec<f64>> = include_str!("hmmwv-motion.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 80);
    for variant in 0..8 {
        let name = if variant < 4 {
            "HMMWV_Full"
        } else {
            "HMMWV_Reduced"
        };
        let method = if variant & 1 == 0 {
            ContactMethod::Nsc
        } else {
            ContactMethod::Smc
        };
        let geometry = BodyGeometry {
            materials: vec![
                ContactMaterialData {
                    mu: 0.125,
                    cr: 0.25,
                    young: 1e7,
                    ..Default::default()
                },
                ContactMaterialData {
                    mu: 0.5,
                    cr: 0.125,
                    ..Default::default()
                },
            ],
            coll_spheres: vec![
                SphereShape::new(Vec3::new(-0.5, 0., 0.), 0.4, 1),
                SphereShape::new(Vec3::new(0.5, 0., 0.), 0.4, 0),
            ],
            ..BodyGeometry::default()
        };
        let mut model = VehicleModel::new(name).unwrap();
        model.set_tire_type(TireKind::TMeasy);
        model.set_contact_method(method);
        model.set_compiled_quirks(true);
        let collision = model.chassis_collision_geometry(method, &geometry).unwrap();
        assert_eq!(collision.shape_instances().len(), 2);
        assert!(model.set_init_position(Frame::new(Vec3::Z, Quat::IDENTITY)));
        let mut m = model
            .initialize_with_geometry(&|_| None, Some(&geometry))
            .unwrap();
        m.world.set_compiled_quirks(CompiledQuirks {
            revolute_spherical_jacobian: true,
            ..Default::default()
        });
        let z = if variant & 2 == 0 { 0.3 } else { 0.401 };
        for x in [0.5, -0.5] {
            let mut stop = Body::new(1., Vec3::new(x, 0., z)).unwrap();
            stop.fixed = true;
            stop.radius = 0.2;
            stop.hertz_material.young = 2e7;
            m.world.add_body(stop);
        }
        for step in 1..=10 {
            m.synchronize(&DriverCommands::default()).unwrap();
            m.advance(1e-4).unwrap();
            let frame = m.vehicle.ref_frame(&m.world).unwrap().frame;
            let (p, q) = (frame.position, frame.rotation);
            let actual = [
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                m.vehicle.speed(&m.world).unwrap(),
            ];
            let expected = &rows[(variant % 4 * 2 + variant / 4) * 10 + step - 1];
            assert_eq!(expected.len(), 11);
            let hits = if variant & 2 == 0 { 0 } else { 2 };
            assert_eq!(&expected[..3], &[variant as f64, step as f64, hits as f64]);
            assert_eq!(m.world.contact_reports().len(), hits);
            // Peak differences in the full and reduced models were 6.2e-10 m,
            // 5.9e-11 quaternion units and 1.14e-5 m/s against the 150-sweep solver.
            let limits = [2e-9, 2e-9, 5e-10, 2e-10, 2e-10, 2e-10, 2e-10, 3e-5];
            for (i, (a, b)) in actual.iter().zip(&expected[3..]).enumerate() {
                assert!(
                    (a - b).abs() <= limits[i],
                    "{variant} step {step} field {i}: {a} vs {b}"
                );
            }
        }
    }
}
