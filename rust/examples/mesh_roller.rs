//! Compare mesh-roller.mjs with native DEM and resume the Wasm checkpoint
//! at 60 ms while the translating triangle still carries tangential load.
use chrono_rs::{
    dem::{Dem, Friction, Mesh},
    math::{Frame, Vec3},
    surface::TriangleMesh,
};
use std::{env, fs, sync::Arc};

const DT: f64 = 0.0001;
const SPEED: f64 = 0.4;
const RADIUS: f64 = 0.05;
const DEPTH: f64 = 0.0005;

fn scene() -> Dem {
    let bounds = Vec3::new(1., 1., 1.);
    let mut sim = Dem::new(RADIUS, 0.1, 19620., 1000., -9.81 * Vec3::Z, -bounds, bounds).unwrap();
    assert!(sim.set_multi_step_friction(Friction {
        coefficient: 0.2,
        stiffness: 20000.,
        damping: 1500.,
    }));
    // One upward-facing triangle keeps the contact clear of shared edges.
    let surface = TriangleMesh::new(
        vec![
            Vec3::new(-0.5, -0.5, 0.),
            Vec3::new(0.5, -0.5, 0.),
            Vec3::new(0.5, 0.5, 0.),
        ],
        vec![[0, 1, 2]],
    )
    .unwrap();
    sim.add_mesh(Mesh {
        surface: Arc::new(surface),
        mass: 1.,
        frame: Frame::IDENTITY,
        velocity: SPEED * Vec3::X,
        angular_velocity: Vec3::ZERO,
    })
    .unwrap();
    sim.add_particle(Vec3::new(0.1, -0.1, RADIUS - DEPTH), Vec3::ZERO)
        .unwrap();
    sim
}

fn advance(sim: &mut Dem) {
    let velocity = SPEED * Vec3::X;
    let frame = Frame {
        position: velocity * sim.time(),
        ..Frame::IDENTITY
    };
    assert!(sim.set_mesh_motion(0, frame, velocity, Vec3::ZERO));
    sim.step(DT).unwrap();
}

fn sample(sim: &Dem) -> [f64; 10] {
    let grain = sim.particle(0).unwrap();
    let omega = sim.angular_velocity(0).unwrap().y;
    // Slip uses the contact midpoint, while the spin impulse acts at R.
    let slip = grain.velocity.x - (RADIUS - DEPTH / 2.) * omega - SPEED;
    let force = sim.mesh_forces()[0];
    [
        sim.time(),
        sim.meshes()[0].frame.position.x,
        grain.position.x,
        grain.position.z,
        grain.velocity.x,
        omega,
        slip,
        force.x,
        force.z,
        sim.mesh_torques()[0].y,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected mesh-roller.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected mesh-roller.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut native = scene();
    let mut replay = Dem::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    let mut worst = 0_f64;
    for i in 0..=1200 {
        if i > 0 {
            advance(&mut native);
        }
        if i > 600 {
            advance(&mut replay);
        }
        if i % 30 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing mesh sample").split(',');
        let resumed = (i >= 600).then(|| sample(&replay));
        for (j, value) in sample(&native).into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            for actual in [Some(value), resumed.map(|s| s[j])].into_iter().flatten() {
                let error = (actual - measured).abs();
                assert!(error < 1e-8, "step {i}, column {j}, {actual} vs {measured}");
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 DEM mesh samples, maximum absolute difference {worst:e}");
}
