//! Replay y-up.mjs. The grid has a local Z height, while gravity and
//! the force on the 18 kg stamp act along the world Y axis.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    scm::Grid,
    soil::Soil,
};
use std::{env, f64::consts::FRAC_1_SQRT_2, fs};

const DT: f64 = 0.001;
const REFERENCE: Frame = Frame {
    position: Vec3::new(0., 0.2, 0.3),
    rotation: Quat::new(FRAC_1_SQRT_2, -FRAC_1_SQRT_2, 0., 0.),
};

fn scene() -> System {
    let mut world = System::new(-9.81 * Vec3::Y);
    let stamp = Body::cuboid(18., Vec3::new(0., 0.249, 0.3), Vec3::new(0.15, 0.1, 0.15)).unwrap();
    let id = world.add_body(stamp);
    let soil = Soil {
        k_phi: 1.2e6,
        cohesion: 0.,
        friction_deg: 30.,
        damping: 5e4,
        ..Soil::default()
    };
    let mut grid = Grid::new(Vec3::new(-0.1, -0.1, 0.), 5, 5, 0.05, soil)
        .unwrap()
        .with_reference_frame(REFERENCE)
        .unwrap();
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world
}

fn sample(world: &System) -> [f64; 9] {
    let stamp = world.body(0).unwrap();
    let grid = world.scm().unwrap();
    let node = grid.node(3, 3).unwrap();
    let probe = grid.world_surface(3, 3).unwrap();
    assert_eq!(grid.reference_frame(), REFERENCE);
    assert!((probe.initial_position - Vec3::new(0.05, 0.2, 0.25)).norm() < 1e-12);
    assert!((probe.position - probe.initial_position - node.level * Vec3::Y).norm() < 1e-12);
    assert!((probe.initial_normal - Vec3::Y).norm() < 1e-12);
    let force = world.scm_load(0).unwrap().force;
    assert!((force - 0.0225 * node.stress.pressure * Vec3::Y).norm() < 1e-7);
    [
        world.time(),
        stamp.position.y,
        stamp.velocity.y,
        force.y,
        grid.stats().active as f64,
        node.level,
        probe.position.y,
        node.history.plastic_sinkage,
        node.stress.pressure,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected y-up.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected y-up.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for step in 0..=400 {
        if step > 0 {
            native.step(DT).unwrap();
        }
        if step == 1 {
            // Each of nine 50 mm cells starts 1 mm below grade at rest.
            let expected = 9. * 0.05_f64.powi(2) * 1.2e6 * 0.001_f64.powf(1.1);
            assert!((native.scm_load(0).unwrap().force.y - expected).abs() < 1e-8);
        }
        if step > 200 {
            replay.step(DT).unwrap();
        }
        if step % 10 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing Y-up sample").split(',');
        // Soil history is persistent. Loads resume after the next step.
        let resumed = (step > 200).then(|| sample(&replay));
        for (j, value) in sample(&native).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(
                    error < 1e-6,
                    "step {step}, column {j}, {actual} vs {measured}"
                );
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    assert!((replay.scm_load(0).unwrap().force.y - 18. * 9.81).abs() < 0.01);
    println!("41 Y-up samples, maximum absolute difference {worst:e}");
}
