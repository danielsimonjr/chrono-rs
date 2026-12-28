//! Native half of rust/tests/vehicle_train.mjs. Generate pre-unification archives with
//! the native Train and Couplings encoders, then read back the WebAssembly world.
#[path = "support/coupled.rs"]
mod coupled;
#[path = "support/standalone.rs"]
mod standalone;
use chrono_rs::{
    coupled::Couplings,
    hmmwv::HmmwvReduced,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::{
        checkpoint::{save_train, Train},
        Link, Shaft,
    },
};
use std::{env, fs, path::Path};

const DT: f64 = 1. / 1024.;

fn generate(dir: &Path) {
    fs::create_dir_all(dir).unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = HmmwvReduced::install(
        &mut world,
        &mut train,
        &mut links,
        Frame::new(Vec3::Z * 2., Quat::IDENTITY),
        0.,
        [0.; 4],
    )
    .unwrap();
    let (wheel, free, gear) = (car.front.shafts[0], train.shafts.len(), train.links.len());
    let shaft = Shaft {
        inertia: 0.7,
        angle: 0.,
        speed: 0.,
        torque: 21.,
        fixed: false,
    };
    train.shafts.push(shaft);
    train.links.push(Link::Gear {
        a: wheel,
        b: free,
        ratio: -2.,
    });
    let archive = links.checkpoint(&world, &train).unwrap();
    fs::write(dir.join("legacy-coupled.bin"), archive).unwrap();
    fs::write(
        dir.join("legacy-standalone.bin"),
        save_train(&train).unwrap(),
    )
    .unwrap();
    links.step(&mut world, &mut train, DT).unwrap();
    let (a, b) = (train.shafts[wheel], train.shafts[free]);
    let expected = format!(
        "{wheel} {free} {gear} {} {} {} {} {}\n",
        a.angle, a.speed, b.angle, b.speed, train.reactions[gear]
    );
    fs::write(dir.join("native-step.txt"), expected).unwrap();

    // The old writer could nest a separate system train. There is no
    // unambiguous choice of which shaft zero is referenced on migration.
    world.add_shaft(shaft).unwrap();
    fs::write(
        dir.join("legacy-ambiguous.bin"),
        links.checkpoint(&world, &train).unwrap(),
    )
    .unwrap();
}

fn verify(dir: &Path) {
    let bytes = fs::read(dir.join("mixed.bin")).unwrap();
    let legacy = |name| fs::read(dir.join(name)).unwrap();
    let (links, scene, train) = coupled::restore(&legacy("legacy-coupled.bin")).unwrap();
    assert!(scene.shaft_train().is_none());
    assert!(!links.links.is_empty());
    let shafts = standalone::restore(&legacy("legacy-standalone.bin")).unwrap();
    assert_eq!(train.shafts.len(), shafts.shafts.len());
    assert!(coupled::restore(&legacy("legacy-ambiguous.bin")).is_none());
    // Only the world representation preserves the removed shaft slot.
    assert!(coupled::restore(&bytes).is_none());
    assert!(standalone::restore(&bytes).is_none());
    let mut world = System::from_checkpoint(&bytes).unwrap();
    let free = world.search_shaft("input").unwrap();
    let result = fs::read_to_string(dir.join("wasm-step.txt")).unwrap();
    let expected: Vec<f64> = result
        .split_whitespace()
        .map(|v| v.parse().unwrap())
        .collect();
    let [wheel, gear] = [expected[0] as usize, expected[1] as usize];
    assert_eq!(world.shaft_ids().len(), free + 1);
    assert_eq!(world.shaft_train().unwrap().shafts.len(), free + 2);
    assert!(world.shaft(free + 1).is_none());
    world.step(DT).unwrap();
    let train = world.shaft_train().unwrap();
    let (a, b) = (train.shafts[wheel], train.shafts[free]);
    let actual = [a.angle, a.speed, b.angle, b.speed, train.reactions[gear]];
    assert_eq!(actual.len() + 2, expected.len());
    for (value, reference) in actual.into_iter().zip(&expected[2..]) {
        assert!(
            (value - reference).abs() < 1e-10 * reference.abs().max(1.),
            "{value} vs {reference}"
        );
    }
}

fn main() {
    let args: Vec<_> = env::args().collect();
    match args[1].as_str() {
        "save" => generate(Path::new(&args[2])),
        "verify" => verify(Path::new(&args[2])),
        _ => panic!("expected save or verify and an exchange directory"),
    }
}
