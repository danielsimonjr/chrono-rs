//! Replay hillside.mjs and its midpoint checkpoint. The slope rises 5 m
//! per 12 m along +Y. Track the rut at the uphill edge of the initial skid.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, System},
    scm::{Grid, HeightMap},
    soil::Soil,
};
use std::{env, fs};

const DT: f64 = 0.001;
const COS: f64 = 12. / 13.;
const NORMAL: Vec3 = Vec3::new(0., -5. / 13., COS);

fn scene() -> System {
    let mut world = System::new(-Vec3::Z * 9.81);
    // Rotate about X. The sole projects to a 0.4 m square on the XY plane
    // and starts 10 mm into the hillside, measured along its normal.
    let mut skid =
        Body::cuboid(200., Vec3::Z * (0.04 / COS), Vec3::new(0.4, 0.4 / COS, 0.1)).unwrap();
    skid.orientation = Quat::new(5., 1., 0., 0.).normalized();
    skid.inertia = Vec3::new(300., 300., 300.);
    let id = world.add_body(skid);
    let soil = Soil {
        cohesion: 0.,
        friction_deg: 10.,
        elastic: 8e6,
        damping: 3e4,
        ..Soil::default()
    };
    let map = HeightMap {
        width: 2,
        height: 2,
        pixels: &[255, 255, 0, 0],
        min: 0.,
        max: 0.6,
    };
    let mut grid =
        Grid::from_height_map(Vec3::new(-0.3, -0.72, -0.3), 16, 37, 0.04, soil, map).unwrap();
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world
}

fn sample(world: &System) -> [f64; 13] {
    let skid = world.body(0).unwrap();
    let force = world.scm_load(0).unwrap().force;
    let grid = world.scm().unwrap();
    let surface = grid.sample(0.02, 0.2).unwrap();
    assert_eq!((surface.column, surface.row), (8, 23));
    assert!((surface.initial_normal - NORMAL).norm() < 1e-12);
    let probe = grid.node(8, 23).unwrap();
    [
        world.time(),
        skid.position.y,
        skid.position.z,
        skid.velocity.y,
        force.y,
        force.z,
        grid.stats().active as f64,
        surface.initial_level,
        surface.level,
        surface.normal.y,
        probe.history.plastic_sinkage,
        probe.history.shear_displacement,
        probe.stress.pressure,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected hillside.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected hillside.csv")).unwrap();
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
            let expected = NORMAL * (0.16 * 2e6 * 0.01_f64.powf(1.1));
            assert!((native.scm_load(0).unwrap().force - expected).norm() < 1e-7);
        }
        if step > 200 {
            replay.step(DT).unwrap();
        }
        if step % 10 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing hillside sample").split(',');
        // Restoring preserves heights and history. Loads resume on the next step.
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
    let rut = replay.scm().unwrap().surface(8, 23).unwrap();
    assert!(rut.initial_level - rut.level > 0.005);
    assert!((rut.normal - NORMAL).norm() > 0.01);
    println!("41 hillside samples, maximum absolute difference {worst:e}");
}
