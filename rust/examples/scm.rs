//! Compare the loaded skid on deformable soil with the WebAssembly trace.
//! Continue the Wasm checkpoint at 0.1 s, while the probe is still loaded.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    scm::Grid,
    soil::Soil,
};
use std::{env, fs};

const DT: f64 = 0.0005;

fn scene() -> System {
    let mut world = System::new(-Vec3::Z * 9.81);
    // Begin 10 mm into the soil. The attached load limits pitch under shear.
    let mut skid = Body::cuboid(200., Vec3::Z * 0.04, Vec3::new(0.4, 0.4, 0.1)).unwrap();
    skid.velocity = Vec3::X * 2.;
    skid.inertia = Vec3::new(300., 300., 300.);
    let id = world.add_body(skid);
    let soil = Soil {
        cohesion: 0.,
        friction_deg: 30.,
        elastic: 8e6,
        damping: 3e4,
        ..Soil::default()
    };
    let mut grid = Grid::new(Vec3::new(-0.3, -0.3, 0.), 31, 16, 0.04, soil).unwrap();
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world
}

fn sample(world: &System) -> [f64; 12] {
    let skid = world.body(0).unwrap();
    let force = world.scm_load(0).unwrap().force;
    let grid = world.scm().unwrap();
    // The same point at (0.02, -0.02) m retains its history after unloading.
    let probe = grid.node(8, 7).unwrap();
    [
        world.time(),
        skid.position.x,
        skid.position.z,
        skid.velocity.x,
        skid.velocity.z,
        force.x,
        force.z,
        grid.stats().active as f64,
        probe.level,
        probe.history.plastic_sinkage,
        probe.history.shear_displacement,
        probe.stress.pressure,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected scm.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected scm.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for i in 0..=400 {
        if i > 0 {
            native.step(DT).unwrap();
        }
        if i > 200 {
            replay.step(DT).unwrap();
        }
        if i % 10 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing SCM sample").split(',');
        // Checkpoints retain the terrain history. Loads and stresses are
        // recomputed on the first step after restore.
        let resumed = (i > 200).then(|| sample(&replay));
        for (j, value) in sample(&native).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(error < 1e-6, "step {i}, column {j}, {actual} vs {measured}");
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 SCM skid samples, maximum absolute difference {worst:e}");
}
