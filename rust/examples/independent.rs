//! Compare MacPherson and multi-link front axle test stands. Resume the
//! Wasm checkpoint while both left spindles are under the same load.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    axle::{MultiLinkSpec, StrutSpec},
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, PitmanSpec},
};
use std::{env, f64::consts::PI, fs};

struct Stand {
    actuator: usize,
    spindles: [usize; 2],
    spring: usize,
    shock: usize,
}

impl Stand {
    fn sample(&self, world: &System) -> [f64; 4] {
        let [left, right] = self.spindles.map(|id| &world.bodies()[id]);
        let axis = left.direction_to_world(Vec3::Y);
        [
            1000. * (left.position.z - right.position.z),
            (-axis.x).atan2(axis.y).to_degrees(),
            world.spring_state(self.spring).unwrap().force,
            world.spring_state(self.shock).unwrap().force,
        ]
    }
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected suspension checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected independent.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let mount = Frame::new(
        Vec3::new(1.1, 0., -0.4),
        Quat::new(0.98699637, 0., 0.16074256, 0.),
    );
    // Retain only the handles needed to apply the load and sample each rig.
    macro_rules! stand {
        ($offset:expr, $spec:ty, $file:literal) => {{
            let mut base = Body::new(1., Vec3::new(0., $offset, 0.)).unwrap();
            base.fixed = true;
            let id = world.add_body(base);
            let steering = PitmanSpec::from_json(include_str!(
                "../../data/vehicle/generic/steering/PitmanArm.json"
            ))
            .unwrap()
            .install(&mut world, id, mount)
            .unwrap();
            let axle = <$spec>::from_json(include_str!(concat!(
                "../../data/vehicle/generic/suspension/",
                $file
            )))
            .unwrap()
            .install(
                &mut world,
                &mut train,
                &mut couplings,
                id,
                Vec3::new(1.25, 0., -0.21),
                [0.; 2],
                Some(steering.link),
            )
            .unwrap();
            Stand {
                actuator: steering.actuator,
                spindles: axle.spindles,
                spring: axle.springs[0],
                shock: axle.shocks[0],
            }
        }};
    }
    let rigs = [
        stand!(0., StrutSpec, "MacPhersonStrut.json"),
        stand!(3., MultiLinkSpec, "MultiLink.json"),
    ];
    let mut worst_force = 0_f64;
    for i in 0..=240 {
        let input = 0.08 * (PI * f64::from(i) / 240.).sin().powi(2);
        let load = if i > 40 && i <= 180 { 3500. } else { 0. };
        if i == 96 {
            (couplings, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            for rig in &rigs {
                assert!(set_steering(&mut world, rig.actuator, input));
                world
                    .body_mut(rig.spindles[0])
                    .unwrap()
                    .apply_force(Vec3::Z * load);
            }
            couplings.step(&mut world, &mut train, 0.0001).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        let native = [world.time(), input, load]
            .into_iter()
            .chain(rigs.iter().flat_map(|rig| rig.sample(&world)));
        let mut fields = rows.next().expect("missing suspension sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if matches!(j, 5 | 6 | 9 | 10) {
                worst_force = worst_force.max(error);
                1e-3 // N
            } else {
                1e-6
            };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("61 suspension samples, maximum force difference {worst_force:e} N");
}
