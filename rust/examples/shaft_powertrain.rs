//! Recreate the HMMWV launch from its JSON maps, then replay the Wasm
//! checkpoint at one second through both upshifts and compare the CSV.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    math::Vec3,
    physics::{Body, System},
    powertrain::ShaftPowertrainSpec,
    shaft::{checkpoint::Train, Shaft},
};
use std::{env, f64::consts::TAU, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected one-second checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected shaft-powertrain.csv")).unwrap();
    let mut rows = csv.lines().skip(1);

    // Follow demo_VEH_WheeledJSON.cpp's HMMWV engine/transmission pairing.
    let spec = ShaftPowertrainSpec::from_json(
        include_str!("../../data/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.json"),
        include_str!("../../data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"),
    )
    .unwrap();
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    let body = world.add_body(chassis);
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    train.shafts.push(Shaft {
        inertia: 30.,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    });
    let ids = spec
        .install(&world, &mut train, &mut couplings, body, 0)
        .unwrap();
    train.engines[ids.engine].throttle = 1.;
    assert_eq!(train.shafts[0].inertia, 30.5);

    let rpm = 60. / TAU;
    let mut worst = 0_f64;
    let mut samples = 0;
    let mut gear = 1;
    for i in 1..=2750 {
        train.shafts[0].torque = -0.2 * train.shafts[0].speed;
        couplings.step(&mut world, &mut train, 0.002).unwrap();
        if i == 500 {
            let (saved, scene, shafts) = resume::restore(&bytes).expect("invalid checkpoint");
            assert!((world.time() - scene.time()).abs() < 1e-10);
            assert_eq!(train.shafts.len(), shafts.shafts.len());
            for (a, b) in train.shafts.iter().zip(&shafts.shafts) {
                assert!((a.speed - b.speed).abs() < 1e-7);
                assert!((a.angle - b.angle).abs() < 1e-7);
            }
            (couplings, world, train) = (saved, scene, shafts);
        }

        let transmission = &train.transmissions[ids.transmission];
        if transmission.gear != gear {
            assert_eq!(transmission.gear, gear + 1);
            gear = transmission.gear;
        } else if i % 25 != 0 {
            continue;
        }
        let engine = train.engines[ids.engine].evaluate(&train.shafts).unwrap();
        let expected = [
            world.time(),
            f64::from(gear),
            transmission.ratio(gear).unwrap(),
            train.shafts[ids.motor].speed * rpm,
            train.shafts[ids.input].speed * rpm,
            train.shafts[0].speed * rpm,
            engine.torque,
            transmission.output_torque,
            couplings.reactions[ids.coupling],
        ];
        let mut fields = rows.next().expect("missing powertrain sample").split(',');
        for (j, value) in expected.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-7,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            worst = worst.max(error);
        }
        samples += 1;
        assert!(fields.next().is_none());
    }
    assert_eq!(gear, 3);
    assert!(rows.next().is_none());
    println!("{samples} shaft powertrain samples, maximum absolute difference {worst:e}");
}
