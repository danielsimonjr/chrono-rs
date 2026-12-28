//! Rebuild both HMMWVs and replay the replica's Wasm checkpoint while the
//! steering is moving and the left front spindle is under load.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::set_steering,
    wheeled::{Axle, Vehicle, VehicleSpec},
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($name:literal) => {
        (
            concat!("hmmwv/", $name, ".json"),
            include_str!(concat!("../../data/vehicle/hmmwv/", $name, ".json")),
        )
    };
}

struct Rig {
    world: System,
    train: Train,
    links: Couplings,
    car: Vehicle,
}

impl Rig {
    fn new(manifest: &str, parts: &BTreeMap<&str, &str>) -> Self {
        let spec = VehicleSpec::from_json(manifest, parts).unwrap();
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = Solver::BarzilaiBorwein;
        let mut train = Train::default();
        let mut links = Couplings::default();
        let car = spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                Frame::IDENTITY,
                0.,
                [0.; 4],
            )
            .unwrap();
        Self {
            world,
            train,
            links,
            car,
        }
    }

    fn advance(&mut self, input: f64, load: f64) {
        assert!(set_steering(
            &mut self.world,
            self.car.steering.actuator(),
            input
        ));
        self.world
            .body_mut(self.car.front.spindles()[0])
            .unwrap()
            .apply_force(Vec3::Z * load);
        self.links
            .step(&mut self.world, &mut self.train, 0.0002)
            .unwrap();
    }

    fn sample(&self) -> [f64; 5] {
        // Generic TSDAs follow the file order, spring pair then damper pair.
        let (spring, shock) = match &self.car.front {
            Axle::Generic(a) => (a.springs[0], a.springs[2]),
            Axle::Double(a) => (a.springs[0], a.shocks[0]),
            _ => panic!("unexpected HMMWV front axle"),
        };
        let bodies = self.world.bodies();
        let chassis = &bodies[self.car.chassis.body];
        let [left, right] = self.car.front.spindles().map(|id| &bodies[id]);
        let delta = chassis.direction_to_local(left.position - right.position);
        let axis = chassis.direction_to_local(left.direction_to_world(Vec3::Y));
        let spring = self.world.spring_state(spring).unwrap();
        [
            1000. * delta.z,
            (-axis.x).atan2(axis.y).to_degrees(),
            1000. * spring.length,
            spring.force,
            self.world.spring_state(shock).unwrap().force,
        ]
    }
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected replica.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected replica.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let parts = BTreeMap::from([
        part!("chassis/HMMWV_Chassis"),
        part!("steering/HMMWV_PitmanArm"),
        part!("wheel/HMMWV_Wheel"),
        part!("suspension/HMMWV_DoubleWishboneFront"),
        part!("suspension/HMMWV_DoubleWishboneFront_replica"),
        part!("suspension/HMMWV_DoubleWishboneRear"),
        part!("brake/HMMWV_BrakeSimple_Front"),
        part!("brake/HMMWV_BrakeSimple_Rear"),
        part!("driveline/HMMWV_Driveline2WD"),
    ]);
    let mut replica = Rig::new(
        include_str!("../../data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_replica.json"),
        &parts,
    );
    let mut stock = Rig::new(
        include_str!("../../data/vehicle/hmmwv/vehicle/HMMWV_Vehicle.json"),
        &parts,
    );
    assert!(matches!(replica.car.front, Axle::Generic(_)));
    assert!(matches!(stock.car.front, Axle::Double(_)));

    let mut worst = 0_f64;
    for i in 0..=120 {
        let input = 0.04 * (PI * f64::from(i) / 120.).sin().powi(2);
        let load = if i > 24 && i <= 90 { 9000. } else { 0. };
        if i > 0 {
            stock.advance(input, load);
            if i == 48 {
                (replica.links, replica.world, replica.train) =
                    resume::restore(&bytes).expect("invalid checkpoint");
            } else {
                replica.advance(input, load);
            }
        }
        if i % 3 != 0 {
            continue;
        }
        let native = [replica.world.time(), input, load]
            .into_iter()
            .chain(replica.sample())
            .chain(stock.sample());
        let mut fields = rows.next().expect("missing HMMWV sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if matches!(j, 6 | 7 | 11 | 12) {
                worst = worst.max(error);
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
    println!("41 HMMWV suspension comparisons, maximum native/Wasm force difference {worst:e} N");
}
