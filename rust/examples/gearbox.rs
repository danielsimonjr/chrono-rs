//! Replay the free-housing right-angle gearbox from a Wasm checkpoint.
#[path = "support/coupled.rs"]
mod resume;
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected gearbox.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid gearbox checkpoint");
    let mut rows = csv.lines().skip(1);
    let mut worst = 0_f64;
    for i in 1..=1000 {
        couplings.step(&mut world, &mut train, 0.002).unwrap();
        let a = train.shafts[0].speed;
        let b = train.shafts[1].speed;
        let body = &world.bodies()[0];
        let w = body.orientation.conjugate().rotate(body.angular_velocity);
        let (input, output, housing) = couplings.gearbox_reactions(0).unwrap();
        let power = input * a + output * b + housing.dot(w);
        assert!((0.5 * (a + w.x) - b - w.z).abs() < 1e-8);
        assert!(power.abs() < 1e-8);
        if i % 5 != 0 {
            continue;
        }
        let expected = [
            world.time(),
            a,
            b,
            w.x,
            w.y,
            w.z,
            input,
            output,
            housing.x,
            housing.y,
            housing.z,
            power,
        ];
        let mut fields = rows.next().expect("missing gearbox sample").split(',');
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
    println!("200 gearbox samples, maximum absolute difference {worst:e}");
}
