//! Compare two erosion angles under a settling stamp. Replay the 3° case
//! from the WebAssembly checkpoint made by side-ruts.mjs.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    scm::{Bulldozing, Grid},
    soil::Soil,
};
use std::{env, fs};

const DT: f64 = 0.001;
const SPACING: f64 = 0.05;

fn scene(settings: Bulldozing) -> System {
    let mut world = System::new(-9.81 * Vec3::Z);
    let stamp = Body::cuboid(18., Vec3::Z * 0.049, Vec3::new(0.15, 0.15, 0.1)).unwrap();
    let id = world.add_body(stamp);
    let soil = Soil {
        k_phi: 1.2e6,
        cohesion: 0.,
        friction_deg: 30.,
        damping: 5e4,
        ..Soil::default()
    };
    let mut grid = Grid::new(Vec3::new(-0.3, -0.3, 0.), 13, 13, SPACING, soil)
        .unwrap()
        .with_bulldozing(settings)
        .unwrap();
    grid.add_body(id, None, None).unwrap();
    assert!(world.set_scm(Some(grid)));
    world
}

// Volume in cm³ above the original flat reference, including any remainder.
fn volume(grid: &Grid) -> f64 {
    let mut sum = 0.;
    let [columns, rows] = grid.dimensions();
    for row in 0..rows {
        for column in 0..columns {
            let movement = grid.soil_movement(column, row).unwrap();
            sum += movement.reference_level + movement.remainder;
        }
    }
    sum * SPACING.powi(2) * 1e6
}

fn sample(standard: &System, shallow: &System) -> [f64; 13] {
    let base = standard.scm().unwrap();
    let grid = shallow.scm().unwrap();
    let settings = grid.bulldozing().unwrap();
    assert_eq!(settings.erosion_angle_deg, 3.);
    assert_eq!(base.bulldozing().unwrap().erosion_angle_deg, 40.);
    let center = grid.node(6, 6).unwrap();
    let plastic = center.history.plastic_sinkage;
    // Plastic compression of the nine loaded cells supplies twelve adjacent
    // nodes. At the default angle no neighbor is steep enough to erode.
    let expected = 1.2 * 9. * SPACING.powi(2) * plastic * 1e6;
    let berm = volume(grid);
    assert!((berm - expected).abs() < 1e-7 && (volume(base) - expected).abs() < 1e-7);
    let peak = base.node(8, 6).unwrap().level;
    assert!((peak * 12. * SPACING.powi(2) * 1e6 - expected).abs() < 1e-7);
    let [a, b, c] = [8, 9, 10].map(|col| grid.node(col, 6).unwrap().level);
    [
        shallow.time(),
        shallow.body(0).unwrap().position.z,
        shallow.scm_load(0).unwrap().force.z,
        center.level,
        plastic,
        peak,
        a,
        b,
        c,
        ((a - b) / SPACING).atan().to_degrees(),
        berm,
        expected,
        grid.erosion_node_count() as f64,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected side-ruts.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected side-ruts.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut standard = scene(Bulldozing::default());
    let mut shallow = scene(Bulldozing {
        erosion_angle_deg: 3.,
        ..Bulldozing::default()
    });
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for step in 0..=400 {
        if step > 0 {
            standard.step(DT).unwrap();
            shallow.step(DT).unwrap();
        }
        if step > 200 {
            replay.step(DT).unwrap();
        }
        if step % 10 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing side rut sample").split(',');
        let resumed = (step > 200).then(|| sample(&standard, &replay));
        for (j, value) in sample(&standard, &shallow).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(
                    error < 1e-7,
                    "step {step}, column {j}, {actual} vs {measured}"
                );
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    assert!((replay.scm_load(0).unwrap().force.z - 18. * 9.81).abs() < 0.01);
    println!("41 side rut samples, maximum absolute difference {worst:e}");
}
