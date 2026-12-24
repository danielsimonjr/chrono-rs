//! Replay terrain-mesh.mjs and its checkpoint on the ramp. Chrono's
//! wheeled SCM demo loads bump.obj. Here three inline OBJ quads describe
//! the approach, a 1-in-16 incline and the raised plateau.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    scm::Grid,
    soil::Soil,
    surface::TriangleMesh,
};
use std::{env, fs};

const DT: f64 = 0.001;
const D: f64 = 1. / 32.;
const TRACK: &str = "
v 0 0 0
v 0 0.75 0
v 0.875 0 0
v 0.875 0.75 0
v 1.125 0 0.015625
v 1.125 0.75 0.015625
v 2 0 0.015625
v 2 0.75 0.015625
f 1 3 4 2
f 3 5 6 4
f 5 7 8 6";

fn scene() -> System {
    let mut world = System::new(-Vec3::Z * 9.81);
    // Place the edges midway between grid lines. The attached load limits pitch.
    let start = Vec3::new(-15.5 * D, 0.5 * D, 0.04);
    let mut skid = Body::cuboid(150., start, Vec3::new(10. * D, 12. * D, 0.1)).unwrap();
    skid.velocity = 2.8 * Vec3::X;
    skid.inertia = Vec3::new(300., 300., 300.);
    let id = world.add_body(skid);
    let soil = Soil {
        cohesion: 0.,
        friction_deg: 10.,
        elastic: 8e6,
        damping: 3e4,
        ..Soil::default()
    };
    let track = TriangleMesh::from_obj(TRACK).unwrap();
    let mut grid = Grid::from_mesh(Vec3::ZERO, D, soil, &track, -1000.).unwrap();
    assert_eq!(grid.dimensions(), [63, 23]);
    assert_eq!(grid.origin(), Vec3::new(-31. * D, -11. * D, 0.));
    assert_eq!(grid.spacing(), D);
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world
}

fn sample(world: &System) -> [f64; 13] {
    let skid = world.body(0).unwrap();
    let force = world.scm_load(0).unwrap().force;
    let grid = world.scm().unwrap();
    let ramp = grid.sample(0., 0.).unwrap();
    let probe = grid.node(ramp.column, ramp.row).unwrap();
    assert!((ramp.initial_level - D / 4.).abs() < 1e-12);
    [
        world.time(),
        skid.position.x,
        skid.position.z,
        skid.velocity.x,
        force.x,
        force.z,
        grid.stats().active as f64,
        grid.sample(skid.position.x, 0.).unwrap().initial_level,
        ramp.level,
        ramp.normal.x,
        probe.history.plastic_sinkage,
        probe.history.shear_displacement,
        probe.stress.pressure,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected terrain-mesh.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected terrain-mesh.csv")).unwrap();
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
            let expected = 120. * D * D * 2e6 * 0.01_f64.powf(1.1);
            assert!((native.scm_load(0).unwrap().force.z - expected).abs() < 1e-7);
        }
        if step > 200 {
            replay.step(DT).unwrap();
        }
        if step % 10 != 0 {
            continue;
        }
        // Soil history survives a restart. The next step recomputes forces.
        let resumed = (step > 200).then(|| sample(&replay));
        let mut fields = rows.next().expect("missing terrain sample").split(',');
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
    let probe = replay.scm().unwrap().node(31, 11).unwrap();
    assert!(probe.body.is_none() && probe.history.plastic_sinkage > 0.);
    println!("41 terrain mesh samples, maximum absolute difference {worst:e}");
}
