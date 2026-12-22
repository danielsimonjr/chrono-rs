//! RigidChassis and RigidChassisRear replayed from the real classes (src/tests/rust/rigid-chassis.sh): every chassis
//! file of data/vehicle read by ChassisSpec::from_json and compared with the body mass, COM position, inertia
//! tensor, driver frame and connector points that the C++ classes keep. The numbers are copied from the files; the
//! inertia passes through the composite rule of the Rust reader, which measured 1.4e-13 relative against the
//! tensor of the C++ class, so the tolerance is 1e-12 relative to max(1, |value|).
use chrono_rs::chassis::ChassisSpec;

const TOLERANCE: f64 = 1e-12;
/// The files in the order of the generator, which reads this list.
const FILES: [&str; 31] = [
    "M113/chassis/M113_Chassis.json",
    "M113/chassis/M113_Chassis_box.json",
    "M113/chassis/M113_Chassis_mesh.json",
    "M113_RS/chassis/M113_Chassis.json",
    "MAN/chassis/MAN_10t_Chassis.json",
    "MAN/chassis/MAN_5t_Chassis.json",
    "MAN/chassis/MAN_7t_Chassis.json",
    "Marder/chassis/chassis.json",
    "Nissan_Patrol/json/suv_Chassis.json",
    "Polaris/Polaris_Chassis.json",
    "Polaris/Polaris_Chassis_Variant.json",
    "VW_microbus/json/van_Chassis.json",
    "articulated_chassis/ACV_FrontChassis.json",
    "articulated_chassis/ACV_RearChassis.json",
    "audi/json/audi_Chassis.json",
    "citybus/chassis/CityBus_Chassis.json",
    "duro/chassis/duro_chassis.json",
    "fmi/wheeled_vehicle/Chassis.json",
    "fmi/wheeled_vehicle_ptrain/Chassis.json",
    "gator/json/Gator_Chassis.json",
    "gclass/chassis/G500_Chassis.json",
    "generic/chassis/Chassis.json",
    "hmmwv/chassis/HMMWV_Chassis.json",
    "mtv/chassis/FMTV_Chassis.json",
    "mtv/chassis/MTV_RearChassis.json",
    "sedan/chassis/Sedan_Chassis.json",
    "truck/json/truck_Chassis.json",
    "uaz/chassis/UAZ469_Chassis.json",
    "uaz/chassis/UAZBUS_Chassis.json",
    "ultra_tow/UT_Chassis.json",
    "utv_trailer/UTV_TrailerChassis.json",
];

#[test]
fn chassis_files_match_the_real_classes() {
    let mut worst = 0f64;
    let rows: Vec<Vec<f64>> = include_str!("rigid-chassis.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), FILES.len());
    for (r, file) in rows.iter().zip(FILES) {
        let path = format!("{}/../data/vehicle/{file}", env!("CARGO_MANIFEST_DIR"));
        let text = std::fs::read_to_string(&path).unwrap();
        let spec = ChassisSpec::from_json(&text).unwrap_or_else(|| panic!("{file}: not read"));
        let rear = r[1] == 1.;
        assert_eq!(spec.front.is_some(), rear, "{file}");
        assert_eq!(spec.driver.is_none(), rear, "{file}");
        let p = &spec.properties;
        let i = &p.inertia;
        let driver = spec.driver.unwrap_or(chrono_rs::math::Frame::IDENTITY);
        let q = driver.rotation;
        let front = spec.front.unwrap_or(chrono_rs::math::Vec3::ZERO);
        let mut actual = vec![p.mass, p.com.x, p.com.y, p.com.z];
        for row in 0..3 {
            for col in 0..3 {
                actual.push(i[row][col]);
            }
        }
        actual.extend([
            driver.position.x,
            driver.position.y,
            driver.position.z,
            q.w,
            q.x,
            q.y,
            q.z,
        ]);
        actual.extend([
            spec.rear.x,
            spec.rear.y,
            spec.rear.z,
            front.x,
            front.y,
            front.z,
        ]);
        for (k, (a, e)) in actual.iter().zip(&r[2..]).enumerate() {
            let error = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(error);
            assert!(error <= TOLERANCE, "{file} number {k}: {a} vs {e}");
        }
    }
    println!(
        "rigid chassis: {} files, largest relative error {worst:.3e}",
        FILES.len()
    );
}
