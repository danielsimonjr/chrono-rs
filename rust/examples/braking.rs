//! Replay four HMMWV shaft brakes from the initial Wasm checkpoint.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::brake::ShaftBrake;
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected braking.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid braking checkpoint");
    // Brakes follow the four axles, five driveline shafts, six driveline
    // links and two conical gears. Their order is FL, FR, RL, RR.
    let brakes = [0, 1, 2, 3].map(|i| ShaftBrake {
        shaft: i + 9,
        clutch: i + 6,
        coupling: i + 2,
    });
    let limit = brakes[0].limit(&train).unwrap();
    let ratio = -0.2_f64;
    let inertia = 1.5 + ratio.powi(2) * (1.2 + 4. * train.shafts[0].inertia);
    let drive = train.shafts[4];
    let deceleration = -(drive.torque + 4. * ratio * limit) / inertia;
    let mut previous = drive.speed;
    let mut rows = csv.lines().skip(1);
    let mut worst = 0_f64;
    let dt = 0.005;
    for i in 1..=160 {
        couplings.step(&mut world, &mut train, dt).unwrap();
        let speed = (drive.speed - deceleration * world.time()).max(0.);
        let torque = (inertia * (speed - previous) / dt - drive.torque) / (4. * ratio);
        previous = speed;
        let wheel = |id: usize| train.shafts[id].speed;
        let efforts = brakes.map(|brake| brake.axle_torque(&train).unwrap());
        let expected = [
            world.time(),
            wheel(4),
            speed,
            wheel(0),
            wheel(1),
            wheel(2),
            wheel(3),
            limit,
            torque,
            efforts[0],
            efforts[1],
            efforts[2],
            efforts[3],
        ];
        let mut fields = rows.next().expect("missing braking sample").split(',');
        for (j, value) in expected.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-7,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("160 braking samples, maximum absolute difference {worst:e}");
}
