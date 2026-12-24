//! Replay split-soil.mjs. A prismatic rail holds the penetration at 2 mm
//! while soil drag slows the skid. The two soils and direction of travel
//! follow MySoilParams in demo_VEH_SCMTerrain_RigidTire.cpp.
use chrono_rs::{
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
    scm::{Grid, SoilMap},
    soil::Soil,
};
use std::{env, fs};

const DT: f64 = 0.001;
const D: f64 = 0.04;
const SOFT: Soil = Soil {
    k_phi: 0.2e6,
    k_c: 0.,
    n: 1.1,
    cohesion: 0.,
    friction_deg: 30.,
    janosi: 0.01,
    elastic: 4e7,
    damping: 3e4,
};
const SAND: Soil = Soil {
    k_phi: 5301e3,
    k_c: 102e3,
    n: 0.793,
    cohesion: 1.3e3,
    friction_deg: 31.1,
    janosi: 0.012,
    elastic: 4e8,
    damping: 3e4,
};

fn scene() -> System {
    let mut world = System::new(-Vec3::Z * 9.81);
    let mut anchor = Body::new(1., Vec3::ZERO).unwrap();
    anchor.fixed = true;
    let rail = world.add_body(anchor);
    let start = Vec3::new(0., 0.4, 0.048);
    let mut skid = Body::cuboid(500., start, Vec3::new(0.32, 0.32, 0.1)).unwrap();
    skid.velocity = -2. * Vec3::Y;
    let id = world.add_body(skid);
    let slide = Joint::prismatic(rail, id, start, Vec3::Y, world.bodies()).unwrap();
    world.joints.push(slide);

    // Rows 0 through 17 are LETE sand at negative Y.
    let mut grid = Grid::new(Vec3::new(-0.22, -0.7, 0.), 12, 36, D, SOFT).unwrap();
    let indices = (0..12 * 36).map(|i| usize::from(i / 12 < 18)).collect();
    let map = SoilMap::new(vec![SOFT, SAND], indices).unwrap();
    assert!(grid.set_soil_map(Some(map)));
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world
}

fn sample(world: &System) -> [f64; 12] {
    let grid = world.scm().unwrap();
    let skid = world.body(1).unwrap();
    let load = world.scm_load(1).unwrap();
    let soft = grid.node(6, 18).unwrap();
    let sand = grid.node(6, 17).unwrap();
    [
        world.time(),
        skid.position.y,
        skid.velocity.y,
        load.force.y,
        load.force.z,
        load.torque.x,
        soft.stress.pressure,
        sand.stress.pressure,
        soft.history.plastic_sinkage,
        sand.history.plastic_sinkage,
        soft.history.shear_displacement,
        sand.history.shear_displacement,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected split-soil.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected split-soil.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let grid = replay.scm().unwrap();
    assert_eq!(grid.soil_at(6, 17).unwrap().k_c, SAND.k_c);
    assert_eq!(grid.soil_at(6, 18).unwrap().k_phi, SOFT.k_phi);
    let mut worst = 0_f64;
    for step in 0..=400 {
        if step > 0 {
            native.step(DT).unwrap();
        }
        if step == 200 {
            // The two soils share one 8 × 8 patch spanning seven intervals.
            let pressure = |s: Soil| (s.k_phi + 2. * s.k_c / (7. * D)) * 0.002_f64.powf(s.n);
            let expected = 32. * D * D * (pressure(SOFT) + pressure(SAND));
            let load = native.scm_load(1).unwrap();
            assert!((load.force.z - expected).abs() < 1e-6 && load.torque.x < 0.);
        }
        if step > 200 {
            replay.step(DT).unwrap();
        }
        if step % 10 != 0 {
            continue;
        }
        let resumed = (step > 200).then(|| sample(&replay));
        let mut fields = rows.next().expect("missing split soil sample").split(',');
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
    println!("41 split soil samples, maximum absolute difference {worst:e}");
}
