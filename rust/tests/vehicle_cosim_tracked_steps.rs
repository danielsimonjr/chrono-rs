//! M113 in its own system, both continuously and starting each step from the compiled state. Each step
//! takes the terrain forces with or without overriding the wheel contacts, and is compared with the next
//! compiled state (`src/tests/rust/vehicle-cosim-tracked-steps.sh`).
use chrono_rs::driveline::track::{TrackShoe, TrackedVehicleDescription};
use chrono_rs::driver::DriverInputs;
use chrono_rs::geometry::Contact;
use chrono_rs::math::{Frame, Quat, Vec3};
use chrono_rs::physics::{ContactReport, Hit};
use chrono_rs::vehicle_cosim::stepped_tracked::{
    SteppedTrackedVehicle, TrackedState, MAX_WHEEL_CONTACTS, MIN_STEP,
};
use chrono_rs::vehicle_cosim::tracked_vehicle::{TrackedVehicleModel, TrackedVehicleNode};
use chrono_rs::vehicle_cosim::{BodyState, TerrainForce, TrackedMbs};
use chrono_rs::vehicle_models::tracked_model::TrackedModel;
use chrono_rs::vehicle_models::wrapper::EngineKind;

const TABLE: &str = include_str!("vehicle-cosim-tracked-steps.csv");
const STEPS: usize = 36;
/// The step from state 36 with the sprocket gears moved 0.03 m along their axes, so that the guide pins touch them.
const GUIDE: usize = STEPS + 1;
const STEP: f64 = 5e-4;
const SHOES: [usize; 2] = [63, 64];
/// The sprocket gears of the left and of the right track.
const GEARS: [usize; 2] = [1, 77];

// Position (m), vector part of the relative rotation, velocity (m/s), angular velocity (rad/s) and shaft speed (rad/s) after
// each step. Original bounds cover 3.0e-9, 3.5e-8, 6.1e-6, 1.4e-4 and 1.4e-8 at steps 10 and 29. Moving the compiled bodies by
// one or three units in the last place changes one compiled step by up to 1.2e-10, 6.3e-10, 2.4e-7, 2.5e-6 and 6.2e-9:
// ChSolverBB stops after 100 iterations without convergence and amplifies rounding.
const STATE: [f64; 5] = [9e-9, 1e-7, 2e-5, 4e-4, 4e-8];
/// Contact force (N) relative to 1 N plus the force. Original peak error was 2.9e-11.
const FORCE: f64 = 9e-11;
/// Points, depth (m), and wheel contact normal.
const POINT: f64 = 1e-14;

fn v3(r: &[f64]) -> Vec3 {
    Vec3::new(r[0], r[1], r[2])
}

type Row = (char, Vec<f64>);

fn rows() -> Vec<Row> {
    parse_rows(TABLE)
}

fn parse_rows(table: &str) -> Vec<Row> {
    let row = |l: &str| {
        let values = l.split(',').skip(1).map(|x| x.parse().unwrap());
        (l.chars().next().unwrap(), values.collect())
    };
    table.lines().map(row).collect()
}

fn of(all: &[Row], kind: char, step: usize) -> impl Iterator<Item = &Vec<f64>> {
    all.iter()
        .filter(move |(k, r)| *k == kind && r[0] == step as f64)
        .map(|(_, r)| r)
}

fn state(all: &[Row], step: usize) -> TrackedState {
    let body = |r: &Vec<f64>| BodyState::from_slice(&r[2..]).unwrap();
    TrackedState {
        bodies: of(all, 'B', step).map(body).collect(),
        shaft_speeds: of(all, 'S', step).next().unwrap()[1..].to_vec(),
    }
}

fn hit(r: &[f64]) -> Hit {
    Hit {
        a: r[1] as usize,
        b: r[2] as usize,
        contact: Contact {
            point_a: v3(&r[3..]),
            point_b: v3(&r[6..]),
            normal: v3(&r[9..]),
            depth: r[12],
            effective_radius: 0.1,
        },
    }
}

fn on_gear(h: &Hit) -> bool {
    GEARS.contains(&h.a) || GEARS.contains(&h.b)
}

fn vehicle() -> SteppedTrackedVehicle {
    SteppedTrackedVehicle::new(TrackedModel::new("M113").unwrap()).unwrap()
}

fn node() -> TrackedVehicleNode<SteppedTrackedVehicle> {
    let mut node = TrackedVehicleNode::new(vehicle());
    node.init_loc = Vec3::new(5., 0., 0.59);
    node.initialize_mbs([20., 5.], 0.05, &[]).unwrap();
    node
}

fn differences(got: &TrackedState, want: &TrackedState) -> [f64; 5] {
    let mut e = [0_f64; 5];
    assert_eq!(got.bodies.len(), want.bodies.len());
    assert_eq!(got.shaft_speeds.len(), want.shaft_speeds.len());
    for (a, b) in got.bodies.iter().zip(&want.bodies) {
        let d = [
            (a.pos - b.pos).norm(),
            (a.rot.conjugate() * b.rot).vector().norm(),
            (a.lin_vel - b.lin_vel).norm(),
            (a.ang_vel - b.ang_vel).norm(),
        ];
        for (e, d) in e.iter_mut().zip(d) {
            *e = e.max(d);
        }
    }
    for (a, b) in got.shaft_speeds.iter().zip(&want.shaft_speeds) {
        e[4] = e[4].max((a - b).abs());
    }
    e
}

fn replay_step(
    node: &mut TrackedVehicleNode<SteppedTrackedVehicle>,
    all: &[Row],
    step: usize,
    hits: &[Hit],
    supplied: bool,
) {
    if supplied {
        let given: Vec<Hit> = hits.iter().filter(|h| !on_gear(h)).copied().collect();
        assert!(node.vehicle.set_wheel_contacts(&given));
    }
    for (side, count) in SHOES.into_iter().enumerate() {
        for shoe in 0..count {
            let load = of(all, 'F', step).find(|r| r[1..3] == [side as f64, shoe as f64]);
            let load = load.map_or([Vec3::ZERO; 2], |r| [v3(&r[3..]), v3(&r[6..])]);
            let force = TerrainForce {
                point: node.shoe_position(side, shoe),
                force: load[0],
                moment: load[1],
            };
            node.apply_shoe_force(side, shoe, &force);
        }
    }
    node.advance(STEP).unwrap();
}

#[test]
fn stepped_m113_applies_aerodynamic_drag() {
    let make_node = |drag| {
        let mut model = TrackedModel::new("M113").unwrap();
        assert!(model.set_init_fwd_vel(10.));
        if drag {
            assert!(model.set_aerodynamic_drag(1., 10., 1.2));
        }
        let mut node = TrackedVehicleNode::new(SteppedTrackedVehicle::new(model).unwrap());
        node.init_loc = Vec3::new(5., 0., 0.59);
        node.init_yaw = std::f64::consts::FRAC_PI_2;
        node.initialize_mbs([20., 5.], 0.05, &[]).unwrap();
        node
    };
    let mut control = make_node(false);
    let mut with_drag = make_node(true);
    let speed = |node: &TrackedVehicleNode<SteppedTrackedVehicle>| {
        node.vehicle.state().unwrap().bodies[0].lin_vel.y
    };
    assert_eq!(speed(&control), speed(&with_drag));
    assert!(speed(&control) > 9.);
    for _ in 0..3 {
        control.advance(STEP).unwrap();
        with_drag.advance(STEP).unwrap();
    }
    assert!(speed(&control) - speed(&with_drag) > 1e-5);
}

#[test]
fn stationary_sprocket_reports_the_force_through_the_contact_plane() {
    // Keep the step-23 geometry but remove slip and damping. For the left
    // gear's inner plane ChDefaultContactForceTorqueSMC gives 994.9312314238472 N
    // along X before ChContactSMC::GetContactForce and OnReportContact.
    let mut n = node();
    let mut stationary = state(&rows(), 23);
    stationary.shaft_speeds.fill(0.);
    for body in &mut stationary.bodies {
        body.lin_vel = Vec3::ZERO;
        body.ang_vel = Vec3::ZERO;
    }
    assert!(n.vehicle.set_state(&stationary));
    assert!(n.vehicle.set_wheel_contacts(&[]));
    n.advance(STEP).unwrap();
    let report = n
        .vehicle
        .contacts()
        .into_iter()
        .find(|c| (c.hit.a, c.hit.b) == (1, 18) && c.hit.contact.point_a.y < 1.)
        .unwrap();
    assert_eq!(
        report.force,
        Vec3::new(994.9312314238474, 0.013137551543499793, 595.1462586505227)
    );
}

#[test]
fn each_step_matches_the_compiled_node() {
    replay(false, false, false);
}

#[test]
fn each_step_with_external_contacts_matches_the_compiled_node() {
    replay(true, false, false);
}

#[test]
fn continuous_with_terrain_messages_and_automatic_contacts() {
    replay(false, true, false);
}

#[test]
fn continuous_with_supplied_solver_contacts() {
    replay(true, true, false);
}

#[test]
fn projected_axes_change_the_supplied_trajectory() {
    // Negative control. The C rows contain the first axis of the contact plane.
    // Supplying that axis as the solver input loses bits before the first solve.
    let all = rows();
    let mut node = node();
    for step in 0..3 {
        let hits: Vec<_> = of(&all, 'C', step).map(|r| hit(r)).collect();
        replay_step(&mut node, &all, step, &hits, true);
    }
    let e = differences(&node.vehicle.state().unwrap(), &state(&all, 3));
    assert!(e[0] > STATE[0], "projected control: {e:?}");
}

#[test]
fn continuous_box_cylinder_faces() {
    replay(false, true, true);
    replay(true, true, true);
}

fn replay(supplied: bool, continuous: bool, faces: bool) {
    let all = if faces {
        parse_rows(include_str!("vehicle-cosim-tracked-face.csv"))
    } else {
        rows()
    };
    // A fresh independent system receives only the first system's solver inputs.
    let mut peer = (continuous && !supplied).then(node);
    let mut node = node();
    assert!(node.vehicle.wheel_contact_inputs().is_empty());
    if faces {
        assert!(node.vehicle.set_box_cylinder_faces(true));
        if let Some(other) = &mut peer {
            assert!(other.vehicle.set_box_cylinder_faces(true));
        }
    }
    let start = differences(&node.vehicle.state().unwrap(), &state(&all, 0));
    assert!(start.iter().all(|&e| e <= 1e-15), "{start:?}");
    let (mut worst, mut force, mut point) = ([0_f64; 5], 0_f64, 0_f64);
    let (mut on_gears, mut guides) = (0, 0);
    let mut count = 0;
    let normals = parse_rows(if faces {
        include_str!("vehicle-cosim-tracked-face-inputs.csv")
    } else {
        include_str!("vehicle-cosim-tracked-wheel-inputs.csv")
    });
    let mut restored = 0;
    for step in (0..STEPS).chain([GUIDE]) {
        if !continuous {
            assert!(node.vehicle.set_state(&state(&all, step)));
        } else if step == GUIDE {
            // Displace just the two live gears for the separate guide-pin
            // probe. No state is written during the 36 ordinary advances.
            assert_eq!(count, if faces { 3686 } else { 3563 });
            let mut live = node.vehicle.state().unwrap();
            for (id, delta) in GEARS.into_iter().zip([0.03, -0.03]) {
                let gear = &mut live.bodies[id];
                gear.pos += gear.rot.rotate(Vec3::Y) * delta;
            }
            assert!(node.vehicle.set_state(&live));
            if let Some(other) = &mut peer {
                // The two states were equal before the same gear displacement.
                assert!(other.vehicle.set_state(&live));
            }
        }
        let hits: Vec<Hit> = of(&all, 'C', step).map(|r| hit(r)).collect();
        if continuous {
            // N rows store only wheel normals changed by the projection to the
            // report plane. Compare against the original C rows, never the inputs.
            let mut inputs = hits.clone();
            let mut wheels: Vec<_> = inputs.iter_mut().filter(|h| !on_gear(h)).collect();
            for r in of(&normals, 'N', step) {
                assert_eq!(r.len(), 5);
                let n = &mut wheels[r[1] as usize].contact.normal;
                let raw = v3(&r[2..]);
                assert_ne!(raw, *n);
                assert_eq!(raw * raw.norm_squared().sqrt().recip(), *n);
                *n = raw;
                restored += 1;
            }
            replay_step(&mut node, &all, step, &inputs, supplied);
            let raw = node.vehicle.wheel_contact_inputs();
            let expected: Vec<_> = inputs.into_iter().filter(|h| !on_gear(h)).collect();
            assert_eq!(raw.len(), expected.len());
            if let Some(other) = &mut peer {
                // Both contact laws start from the same geometry as C++.
                if step == 0 {
                    assert_eq!(raw, expected);
                }
                replay_step(other, &all, step, &raw, true);
                assert_eq!(other.vehicle.wheel_contact_inputs(), raw);
                assert!(other.vehicle.state() == node.vehicle.state(), "step {step}");
                // Native detection runs before sprocket callbacks. A supplied wheel
                // callback runs after them. Check both ordered groups independently.
                let mut reports = node.vehicle.contacts();
                reports.rotate_left(raw.len());
                assert!(reports == other.vehicle.contacts(), "step {step}");
            } else {
                assert_eq!(raw, expected, "step {step}");
            }
        } else {
            replay_step(&mut node, &all, step, &hits, supplied);
        }
        let e = differences(&node.vehicle.state().unwrap(), &state(&all, step + 1));
        for (w, e) in worst.iter_mut().zip(e) {
            *w = w.max(e);
        }
        // Pair each report with exactly one table row.
        let mut reports = node.vehicle.contacts();
        assert_eq!(reports.len(), hits.len(), "step {step}");
        count += reports.len();
        for (r, want) in of(&all, 'C', step).zip(&hits) {
            let distance = |h: &Hit| (h.contact.point_a - want.contact.point_a).norm();
            let near = reports
                .iter()
                .enumerate()
                .filter(|(_, c)| (c.hit.a, c.hit.b) == (want.a, want.b));
            let (index, _) = near
                .min_by(|(_, x), (_, y)| distance(&x.hit).total_cmp(&distance(&y.hit)))
                .unwrap();
            let c = reports.swap_remove(index);
            if on_gear(want) {
                on_gears += 1;
                // The registered callback must preserve both input poses.
                if step == 23 {
                    assert_eq!(c.hit.contact.point_a, want.contact.point_a);
                    assert_eq!(c.hit.contact.point_b, want.contact.point_b);
                    assert_eq!(c.hit.contact.depth, want.contact.depth);
                    assert_eq!(c.hit.contact.normal, want.contact.normal);
                }
                // The guide pins touch the side of the gear.
                guides += usize::from(want.contact.normal.y.abs() > 0.9);
                let depth = (c.hit.contact.depth - want.contact.depth).abs();
                point = point.max(distance(&c.hit)).max(depth);
            } else {
                let a = c.hit.contact;
                let b = want.contact;
                point = point
                    .max(distance(&c.hit))
                    .max((a.point_b - b.point_b).norm())
                    .max((a.normal - b.normal).norm())
                    .max((a.depth - b.depth).abs());
            }
            let f = v3(&r[13..]);
            force = force.max((c.force - f).norm() / (1. + f.norm()));
        }
    }
    println!(
        "state {:?} force {force:.1e} sprocket contacts {on_gears}, {point:.1e}",
        worst.map(|e| format!("{e:.1e}"))
    );
    assert!(worst.iter().zip(STATE).all(|(e, bound)| *e <= bound));
    assert!(force <= FORCE);
    assert!(point <= POINT);
    if continuous {
        assert_eq!(restored, normals.len());
    }
    assert_eq!(count, if faces { 3880 } else { 3731 });
    assert!(!node.vehicle.set_box_cylinder_faces(!faces));
    assert!(on_gears > 10);
    assert_eq!(guides, 13);
}

/// The JSON constructor of the node reads `data/vehicle/M113/vehicle/M113_Vehicle_SinglePin.json`; the vehicle of the steps
/// is the class `M113_Vehicle_SinglePin`. Two things differ: the class has its friction coefficients in single precision, and
/// the file places the right idler 5 cm behind the left one.
#[test]
fn the_file_and_the_class_describe_one_vehicle() {
    let read = |name: &str| {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
        std::fs::read_to_string(format!("{root}{name}")).ok()
    };
    let text = read("M113/vehicle/M113_Vehicle_SinglePin.json").unwrap();
    let mut file = TrackedVehicleDescription::from_json(&text)
        .and_then(|d| d.load(read))
        .unwrap();
    let class = TrackedModel::new("M113").unwrap().vehicle_parts().unwrap();
    assert_eq!(file.driveline, class.driveline);
    assert_eq!(file.chassis, class.chassis);
    assert_eq!(file.description.offsets, class.description.offsets);
    let idler = [0, 1].map(|i| file.tracks[i].description.idler.location.x);
    assert_eq!(idler, [-3.95, -4.]);
    for (track, class) in file.tracks.iter_mut().zip(&class.tracks) {
        assert_eq!(class.description.idler.location.x, -3.95);
        track.description.idler.location.x = -3.95;
        assert_eq!(
            track.description.sprocket.location,
            class.description.sprocket.location
        );
        assert_eq!(
            track.description.idler.location,
            class.description.idler.location
        );
        assert_eq!(track.description.shoes.count, class.description.shoes.count);
        assert_eq!(track.brake, class.brake);
        assert_eq!(track.idler, class.idler);
        assert_eq!(track.shoe.mass(), class.shoe.mass());
        assert_eq!(track.suspensions.len(), class.suspensions.len());
        for (a, b) in track.suspensions.iter().zip(&class.suspensions) {
            assert_eq!(a.suspension, b.suspension);
            assert_eq!(
                (a.wheel.mass, a.wheel.inertia),
                (b.wheel.mass, b.wheel.inertia)
            );
        }
        let friction = [&track.shoe, &class.shoe].map(|s| match s {
            TrackShoe::SinglePin(s) => s.contact.materials[0].friction,
            _ => panic!("another shoe"),
        });
        assert_eq!(friction, [Some(0.8), Some(f64::from(0.8_f32))]);
    }
}

#[test]
fn rejected_input_leaves_the_vehicle_unchanged() {
    let all = rows();
    let mut unplaced = vehicle();
    assert!(unplaced.state().is_none() && !unplaced.set_wheel_contacts(&[]));
    assert!(unplaced.wheel_contact_inputs().is_empty());
    assert!(!unplaced.set_state(&state(&all, 0)));
    assert!(unplaced.step(STEP).is_err());
    let nowhere = Frame {
        position: Vec3::new(f64::NAN, 0., 0.),
        rotation: Quat::IDENTITY,
    };
    assert!(unplaced.initialize(nowhere).is_err() && unplaced.state().is_none());

    // A vehicle without a powertrain, and one without a track.
    let mut model = TrackedModel::new("M113").unwrap();
    model.create_track(false);
    assert!(SteppedTrackedVehicle::new(model).is_err());
    assert!(SteppedTrackedVehicle::new(TrackedModel::new("Marder").unwrap()).is_ok());
    let mut simple = TrackedModel::new("M113").unwrap();
    simple.set_engine_type(EngineKind::SimpleMap);
    assert!(SteppedTrackedVehicle::new(simple).is_ok());

    let mut node = node();
    // The synchronization of a step sets shaft speeds of a vehicle in motion.
    assert!(node.vehicle.set_state(&state(&all, 30)));
    let before = node.vehicle.state().unwrap();
    // An invalid replacement must leave the pending override intact.
    assert!(node.vehicle.set_wheel_contacts(&[]));
    assert_eq!(node.vehicle.state().unwrap(), before);

    let given: Vec<Hit> = of(&all, 'C', 0).map(|r| hit(r)).collect();
    let good = given[0];
    let bad = |edit: &dyn Fn(&mut Hit)| {
        let mut h = good;
        edit(&mut h);
        h
    };
    for h in [
        bad(&|h| h.a = GEARS[0]),
        bad(&|h| h.b = GEARS[1]),
        bad(&|h| h.a = 154),
        bad(&|h| h.b = h.a),
        bad(&|h| h.contact.depth = f64::NAN),
        bad(&|h| h.contact.point_b.x = f64::INFINITY),
        bad(&|h| h.contact.normal = Vec3::ZERO),
        bad(&|h| h.contact.effective_radius = 0.),
        bad(&|h| h.contact.effective_radius = -0.1),
    ] {
        assert!(!node.vehicle.set_wheel_contacts(&[good, h]), "{h:?}");
    }
    let many = vec![good; MAX_WHEEL_CONTACTS + 1];
    assert!(!node.vehicle.set_wheel_contacts(&many));

    let edit = |f: &dyn Fn(&mut TrackedState)| {
        let mut s = state(&all, 3);
        f(&mut s);
        s
    };
    for s in [
        edit(&|s| s.bodies.truncate(153)),
        edit(&|s| s.shaft_speeds.push(0.)),
        edit(&|s| s.shaft_speeds[7] = f64::NAN),
        edit(&|s| s.bodies[153].lin_vel.z = f64::INFINITY),
        edit(&|s| s.bodies[0].rot = Quat::new(2., 0., 0., 0.)),
    ] {
        assert!(!node.vehicle.set_state(&s));
    }
    assert_eq!(node.vehicle.state().unwrap(), before);

    node.advance(STEP).unwrap();
    assert!(node.vehicle.contacts().iter().all(|r| on_gear(&r.hit)));
    assert!(node.vehicle.wheel_contact_inputs().is_empty());
    assert!(node.vehicle.set_state(&before));
    assert!(node.vehicle.set_wheel_contacts(&many[1..]));
    assert!(node.vehicle.set_wheel_contacts(&given));
    for h in [0., -STEP, f64::NAN, 1e-300, 0.99 * MIN_STEP] {
        assert!(node.advance(h).is_err());
        assert_eq!(node.vehicle.state().unwrap(), before);
    }
    // The contacts of the refused steps are still those of the next one.
    node.advance(STEP).unwrap();
    assert_eq!(
        node.vehicle
            .contacts()
            .iter()
            .filter(|r| !on_gear(&r.hit))
            .count(),
        given.len()
    );
    assert_eq!(node.vehicle.wheel_contact_inputs(), given);
    // At state 30 there are more wheel contacts than the state-0 override.
    assert!(node.vehicle.set_state(&before));
    node.advance(STEP).unwrap();
    assert!(
        node.vehicle
            .contacts()
            .iter()
            .filter(|r| !on_gear(&r.hit))
            .count()
            > given.len()
    );
    let previous = node.vehicle.wheel_contact_inputs();
    let mut adjusted = good;
    adjusted.contact.effective_radius = 0.075;
    assert!(node.vehicle.set_wheel_contacts(&[adjusted]));
    assert!(node.advance(0.).is_err());
    assert_eq!(node.vehicle.wheel_contact_inputs(), previous);
    assert!(node.vehicle.set_state(&before));
    node.advance(STEP).unwrap();
    assert_eq!(node.vehicle.wheel_contact_inputs(), [adjusted]);
}

/// M113 has no return rollers. Check all three on each side of the Marder at its initial pose.
#[test]
fn marder_rollers_contact_the_upper_shoes() {
    let mut vehicle = SteppedTrackedVehicle::new(TrackedModel::new("Marder").unwrap()).unwrap();
    vehicle.initialize(Frame::IDENTITY).unwrap();
    vehicle.step(STEP).unwrap();
    let reports = vehicle.contacts();
    // Each track starts with the gear, six arm/wheel pairs, the idler carrier and its wheel.
    for (first_roller, first_shoe, end) in [
        (16, 19, 96),
        (111, 114, vehicle.state().unwrap().bodies.len()),
    ] {
        for id in first_roller..first_shoe {
            assert!(
                reports.iter().any(|r| r.hit.a == id
                    && (first_shoe..end).contains(&r.hit.b)
                    && r.hit.contact.depth < 0.
                    && r.force.norm() > 0.),
                "roller {id}"
            );
        }
    }
}

#[test]
fn the_node_drives_the_stepped_vehicle() {
    let mut node = node();
    let before = node.vehicle.state().unwrap();
    // DisconnectDriveline and SetSprocketSpeed act on the shafts of the sprockets.
    node.vehicle.disconnect_driveline();
    node.vehicle.set_sprocket_speed(3.);
    let after = node.vehicle.state().unwrap();
    assert_eq!(after.bodies, before.bodies);
    let set = after.shaft_speeds.iter().filter(|&&s| s == 3.).count();
    assert_eq!(set, 2);
    // A chassis fixed to the ground stays in place in a step, and the shoes fall.
    node.vehicle.set_chassis_fixed(true);
    assert!(node.vehicle.set_wheel_contacts(&[]));
    node.vehicle.step(STEP).unwrap();
    let moved = node.vehicle.state().unwrap();
    assert_eq!(moved.bodies[0], before.bodies[0]);
    assert!(moved.bodies[14].lin_vel.z < 0.);
    assert_eq!(node.vehicle.time(), STEP);
}

/// Both sprockets of a vehicle in the air at `speed` rad/s and full throttle, ten steps later: the speeds of all shafts, those of the sprockets first,
/// left then right.
fn spin(speed: f64, steering: f64, disconnected: bool) -> Vec<f64> {
    let mut vehicle = vehicle();
    vehicle
        .initialize(Frame::new(Vec3::new(0., 0., 5.), Quat::IDENTITY))
        .unwrap();
    if disconnected {
        vehicle.disconnect_driveline();
    }
    vehicle.set_sprocket_speed(7.);
    let shafts = vehicle.state().unwrap().shaft_speeds;
    let sprockets: Vec<usize> = (0..shafts.len()).filter(|&i| shafts[i] == 7.).collect();
    assert_eq!(sprockets.len(), 2);
    vehicle.set_sprocket_speed(speed);
    let inputs = DriverInputs {
        steering,
        throttle: 1.,
        ..DriverInputs::default()
    };
    let forces = SHOES.map(|n| vec![TerrainForce::default(); n]);
    // The powertrain needs some steps to load the driveline.
    for _ in 0..10 {
        vehicle.synchronize(0., &inputs, &forces).unwrap();
        assert!(vehicle.set_wheel_contacts(&[]));
        vehicle.step(STEP).unwrap();
    }
    let after = vehicle.state().unwrap().shaft_speeds;
    let others = (0..after.len()).filter(|i| !sprockets.contains(i));
    sprockets
        .iter()
        .copied()
        .chain(others)
        .map(|i| after[i])
        .collect()
}

/// ChSimpleTrackDriveline.cpp:106: a full steering input to the left takes the torque off the left sprocket, one to the right
/// that off the right sprocket.
#[test]
fn steering_takes_the_torque_off_the_inner_sprocket() {
    let speeds = |steering| {
        let s = spin(0., steering, false);
        [s[0], s[1]]
    };
    let [left, right] = speeds(1.);
    assert!(100. * left.abs() < right.abs(), "{left} {right}");
    let [left, right] = speeds(-1.);
    assert!(left.abs() > 100. * right.abs(), "{left} {right}");
}

#[test]
fn a_disconnected_driveline_does_not_feel_the_sprockets() {
    let drag = |disconnected| {
        let (turning, still) = (spin(3., 0., disconnected), spin(0., 0., disconnected));
        let change = turning.iter().zip(&still).skip(2);
        change.map(|(a, b)| (a - b).abs()).fold(0., f64::max)
    };
    let (apart, joined) = (drag(true), drag(false));
    assert!(apart < 1e-6 && joined > 1e-3, "{apart} {joined}");
}

/// SetChassisFixed before Initialize.
#[test]
fn a_chassis_fixed_before_the_initialization_stays_in_place() {
    let mut vehicle = vehicle();
    vehicle.set_chassis_fixed(true);
    vehicle
        .initialize(Frame::new(Vec3::new(0., 0., 5.), Quat::IDENTITY))
        .unwrap();
    let before = vehicle.state().unwrap().bodies[0];
    assert!(vehicle.set_wheel_contacts(&[]));
    vehicle.step(STEP).unwrap();
    assert_eq!(vehicle.state().unwrap().bodies[0], before);
}

#[test]
fn the_three_json_files_install_and_drive_the_compiled_vehicle() {
    let read = |name: &str| {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
        std::fs::read_to_string(format!("{root}{name}")).ok()
    };
    let vehicle = read("M113/vehicle/M113_Vehicle_SinglePin.json").unwrap();
    let engine = read("M113/powertrain/M113_EngineShafts.json").unwrap();
    let transmission = read("M113/powertrain/M113_AutomaticTransmissionShafts.json").unwrap();
    let make = |e: &str, t: &str| SteppedTrackedVehicle::from_files(&vehicle, e, t, read, false);
    assert!(make("{}", &transmission).is_err());
    assert!(make(&engine, "{}").is_err());
    assert!(
        SteppedTrackedVehicle::from_files(&vehicle, &engine, &transmission, |_| None, false)
            .is_err()
    );

    // Legacy C++ subtracts the shift of the mass-weighted center (#370).
    // Only the explicit compatibility mode should reproduce the negative tensor.
    let trajectory = parse_rows(include_str!("vehicle-cosim-tracked-json.csv"));
    for (quirks, csv) in [
        (false, include_str!("vehicle-cosim-tracked-inertia.csv")),
        (
            true,
            include_str!("vehicle-cosim-tracked-inertia-legacy.csv"),
        ),
    ] {
        let model =
            SteppedTrackedVehicle::from_files(&vehicle, &engine, &transmission, read, quirks)
                .unwrap();
        assert!(model.inertia().is_none());
        let mut probe = TrackedVehicleNode::new(model);
        probe.init_loc = Vec3::new(5., 0., 0.59);
        probe.initialize_mbs([20., 5.], 0.05, &[]).unwrap();
        let trace = parse_rows(csv);
        assert_eq!(trace.len(), 5);
        let mut worst = 0_f64;
        for (step, (kind, row)) in trace.iter().enumerate() {
            assert_eq!((*kind, row[0], row.len()), ('I', step as f64, 18));
            if step != 0 {
                let source = step - 1;
                assert!(probe.vehicle.set_state(&state(&trajectory, source)));
                let hits: Vec<_> = of(&trajectory, 'C', source).map(|r| hit(r)).collect();
                replay_step(&mut probe, &trajectory, source, &hits, true);
            }
            let own = probe.vehicle.inertia().unwrap();
            assert!(own.com.position.is_finite() && own.com.rotation.is_finite());
            assert!(own.inertia.as_flattened().iter().all(|x| x.is_finite()));
            assert!(row.iter().all(|x| x.is_finite()));
            assert!((0..3).all(|k| (own.inertia[k][k] < 0.) == quirks));
            assert!((own.mass - row[1]).abs() <= 1e-12 * row[1]);
            let q = Quat::new(row[5], row[6], row[7], row[8]);
            worst = worst
                .max((own.com.position - v3(&row[2..])).norm())
                .max((own.com.rotation.conjugate() * q).vector().norm());
            let largest = row[9..].iter().fold(0_f64, |m, x| m.max(x.abs()));
            for (a, b) in own.inertia.iter().flatten().zip(&row[9..]) {
                worst = worst.max((a - b).abs() / largest);
            }
        }
        println!("tracked quirks={quirks} COM and relative tensor {worst:e}");
        assert!(worst <= 1e-9);
    }

    let mut post = include_str!("vehicle-cosim-tracked-output.csv").lines();
    for (engine_type, gearbox_type, csv, shafts) in [
        (
            "Shafts",
            "Shafts",
            include_str!("vehicle-cosim-tracked-json.csv"),
            8,
        ),
        (
            "Shafts",
            "SimpleMap",
            include_str!("vehicle-cosim-tracked-shaft-engine.csv"),
            4,
        ),
        (
            "SimpleMap",
            "Shafts",
            include_str!("vehicle-cosim-tracked-map-engine.csv"),
            6,
        ),
        (
            "Simple",
            "Shafts",
            include_str!("vehicle-cosim-tracked-simple-engine.csv"),
            6,
        ),
    ] {
        let engine = read(&format!("M113/powertrain/M113_Engine{engine_type}.json")).unwrap();
        let transmission = read(&format!(
            "M113/powertrain/M113_AutomaticTransmission{gearbox_type}.json"
        ))
        .unwrap();
        let mut node = TrackedVehicleNode::new(make(&engine, &transmission).unwrap());
        node.init_loc = Vec3::new(5., 0., 0.59);
        assert_eq!(node.initialize_mbs([20., 5.], 0.05, &[]).unwrap(), SHOES);
        assert_eq!(node.shoe_mass(), 18.02);
        assert_eq!(node.sprocket_addendum_radius(), 0.2605);
        let all = parse_rows(csv);
        assert_eq!(all.len(), if shafts == 8 { 1014 } else { 1012 });
        assert_eq!(state(&all, 0).shaft_speeds.len(), shafts);
        let start = differences(&node.vehicle.state().unwrap(), &state(&all, 0));
        assert!(start.iter().all(|&e| e <= 1e-15), "{start:?}");
        let check_drive = |vehicle: &SteppedTrackedVehicle, step| {
            let d = vehicle.drive_state().unwrap();
            let row = of(&all, 'D', step).next().unwrap();
            let [left, right] = d.sprocket_torques;
            let actual = [
                d.time,
                left,
                right,
                d.driveshaft_speed,
                d.powertrain.driveshaft_torque,
                d.powertrain.motor_speed,
                f64::from(d.powertrain.gear),
            ];
            let limits = [1e-14, 1e-5, 1e-5, STATE[4], 1e-5, STATE[4], 0.];
            for (i, (value, limit)) in actual.into_iter().zip(limits).enumerate() {
                assert!(
                    (value - row[i + 1]).abs() <= limit,
                    "{engine_type}/{gearbox_type} step {step} field {i}: {value} vs {}",
                    row[i + 1]
                );
            }
        };
        check_drive(&node.vehicle, 0);
        for step in 0..4 {
            let hits = of(&all, 'C', step).map(|r| hit(r)).collect::<Vec<_>>();
            assert!(node.vehicle.set_state(&state(&all, step)));
            replay_step(&mut node, &all, step, &hits, true);
            check_drive(&node.vehicle, step + 1);
            let e = differences(&node.vehicle.state().unwrap(), &state(&all, step + 1));
            println!("{engine_type}/{gearbox_type} step {step}: {e:?}");
            assert!(e.iter().zip(STATE).all(|(e, limit)| *e <= limit));
            if shafts == 8 {
                let record = post.next().unwrap();
                let (prefix, time) = record.strip_prefix("R,").unwrap().rsplit_once(',').unwrap();
                let (results, frame) = node.output([1., 0.5, 0.25, 0.125]).unwrap();
                let timers = "1.0000000e+00  5.0000000e-01  2.5000000e-01  1.2500000e-01  \n";
                assert_eq!(results, prefix.replace(',', "  ") + "  " + timers);
                assert_eq!(frame, format!("{time} \n"));
                assert!(node.output([0., f64::NAN, 0., 0.]).is_none());
            }
        }
    }

    assert_eq!(post.next(), None);

    // Selecting simple maps removes the six shafts of the shafts powertrain.
    let simple = make(
        &read("M113/powertrain/M113_EngineSimpleMap.json").unwrap(),
        &read("M113/powertrain/M113_AutomaticTransmissionSimpleMap.json").unwrap(),
    )
    .unwrap();
    let mut node = TrackedVehicleNode::new(simple);
    node.initialize_mbs([20., 5.], 0., &[]).unwrap();
    assert_eq!(node.vehicle.state().unwrap().shaft_speeds.len(), 2);
}

#[test]
fn double_pin_json_matches_compiled_connector_and_guide_contacts() {
    let read = |name: &str| {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
        std::fs::read_to_string(format!("{root}{name}")).ok()
    };
    let vehicle = read("M113/vehicle/M113_Vehicle_DoublePin.json").unwrap();
    let engine = read("M113/powertrain/M113_EngineShafts.json").unwrap();
    let transmission = read("M113/powertrain/M113_AutomaticTransmissionShafts.json").unwrap();
    let make = |v: &str, quirks| {
        SteppedTrackedVehicle::from_files(v, &engine, &transmission, read, quirks)
    };
    let band = read("M113/vehicle/M113_Vehicle_BandBushing.json").unwrap();
    assert!(make(&band, false).is_err());
    let mixed = vehicle.replace(
        "M113_TrackAssemblyDoublePin_Right",
        "M113_TrackAssemblySinglePin_Right",
    );
    assert_ne!(mixed, vehicle);
    assert!(make(&mixed, false).is_err());
    let two = |name: &str| read(name).map(|s| s.replace("One Connector", "Two Connectors"));
    assert!(
        SteppedTrackedVehicle::from_files(&vehicle, &engine, &transmission, two, false).is_err()
    );
    let compliant = |name: &str| {
        two(name).map(|text|
        text.replace(r#""Number Shoes":"#, r#""Bushing Data": {"Stiffness Linear": 7e7, "Damping Linear": 3500, "Stiffness Rotational": 1e5, "Damping Rotational": 50}, "Number Shoes":"#)
    )
    };
    let one_side = |name: &str| {
        if name.ends_with("_Right.json") {
            two(name)
        } else {
            compliant(name)
        }
    };
    assert!(
        SteppedTrackedVehicle::from_files(&vehicle, &engine, &transmission, one_side, false)
            .is_err()
    );
    for (separate, quirks, table) in [
        (
            false,
            true,
            include_str!("vehicle-cosim-tracked-double-pin-legacy.csv"),
        ),
        (
            false,
            false,
            include_str!("vehicle-cosim-tracked-double-pin.csv"),
        ),
        (
            true,
            false,
            include_str!("vehicle-cosim-tracked-two-connectors.csv"),
        ),
    ] {
        let all = parse_rows(table);
        let expected: Vec<_> = of(&all, 'C', 1).collect();
        let on_gear = |a| a == 1 || a == if separate { 203 } else { 140 };
        let wheels = expected
            .iter()
            .map(|r| hit(r))
            .filter(|h| !on_gear(h.a))
            .collect::<Vec<_>>();
        let drive = if separate {
            SteppedTrackedVehicle::from_files(&vehicle, &engine, &transmission, compliant, quirks)
        } else {
            make(&vehicle, quirks)
        };
        let mut node = TrackedVehicleNode::new(drive.unwrap());
        node.init_loc = Vec3::new(5., 0., 0.59);
        assert_eq!(node.initialize_mbs([20., 5.], 0.05, &[]).unwrap(), SHOES);
        assert_eq!(
            state(&all, 0).bodies.len(),
            if separate { 408 } else { 281 }
        );
        let start = differences(&node.vehicle.state().unwrap(), &state(&all, 0));
        assert!(start.iter().all(|&e| e <= 1e-15), "{start:?}");
        assert_eq!(node.vehicle.shoe_mass(), 22.02);
        assert!(node.vehicle.set_state(&state(&all, 1)));
        assert!(node.vehicle.set_wheel_contacts(&wheels));
        node.advance(STEP).unwrap();
        let e = differences(&node.vehicle.state().unwrap(), &state(&all, 2));
        let mut reports = node.vehicle.contacts();
        assert_eq!(wheels.len(), 55);

        let (mut caps, mut guides) = (0, 0);
        let mut normal = 0_f64;
        let (mut point, mut force) = (0_f64, 0_f64);
        for row in &expected {
            let want = hit(row);
            let got = take_nearest(&mut reports, &want);
            let (a, b) = (got.hit.contact, want.contact);
            point = point
                .max((a.point_a - b.point_a).norm())
                .max((a.point_b - b.point_b).norm())
                .max((a.depth - b.depth).abs());
            normal = normal.max((a.normal - b.normal).norm());
            let f = v3(&row[13..]);
            force = force.max((got.force - f).norm() / (1. + f.norm()));
            if on_gear(want.a) {
                if b.normal.y.abs() > 0.9 {
                    guides += 1;
                } else {
                    caps += 1;
                }
            }
        }
        println!("double pin, separate={separate}: {caps} caps, {guides} guides, force {force:e}, point {point:e}, normal {normal:e}, state {e:?}");
        assert_eq!((caps, guides), (if quirks { 32 } else { 40 }, 14));
        assert!(reports.is_empty());
        assert!(e.iter().zip(STATE).all(|(e, limit)| *e <= limit));
        // Normalization of the cap-to-arc vector amplifies point rounding (1.26e-14 measured).
        assert!(point <= POINT && force <= FORCE && normal <= 3e-14);
    }
}

fn take_nearest(reports: &mut Vec<ContactReport>, want: &Hit) -> ContactReport {
    let (index, _) = reports
        .iter()
        .enumerate()
        .filter(|(_, r)| r.hit.a == want.a && r.hit.b == want.b)
        .min_by(|(_, a), (_, b)| {
            let distance = |p: Vec3| (p - want.contact.point_a).norm();
            distance(a.hit.contact.point_a).total_cmp(&distance(b.hit.contact.point_a))
        })
        .unwrap_or_else(|| panic!("missing {want:?}"));
    reports.swap_remove(index)
}

fn marder_node(brakes: [bool; 2], bds: bool) -> TrackedVehicleNode<SteppedTrackedVehicle> {
    let read = |name: &str| {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
        let mut text = std::fs::read_to_string(format!("{root}{name}")).ok()?;
        for (i, shaft) in brakes.into_iter().enumerate() {
            if !shaft && name.ends_with(&format!("assembly_sp_joints_shafts_{i}.json")) {
                text = text.replace("brake_shafts.json", "brake_simple.json");
            }
        }
        Some(text)
    };
    let mut vehicle = read("Marder/vehicle/marder_sp_joints_shafts.json").unwrap();
    if bds {
        vehicle = vehicle.replace(
            "Marder/driveline/simpleDriveline.json",
            "M113/driveline/M113_TrackDrivelineBDS.json",
        );
    }
    let model = SteppedTrackedVehicle::from_files(
        &vehicle,
        &read("Marder/powertrain/Marder_EngineSimpleMap.json").unwrap(),
        &read("Marder/powertrain/Marder_AutomaticTransmissionSimpleMap.json").unwrap(),
        read,
        false,
    )
    .unwrap();
    let mut node = TrackedVehicleNode::new(model);
    node.init_loc = Vec3::new(5., 0., 1.);
    assert_eq!(node.initialize_mbs([20., 5.], 0.05, &[]).unwrap(), [77, 78]);
    node
}

#[test]
fn tracked_shafts_follow_the_assembly_order_even_with_different_brakes() {
    for brakes in [[false, false], [true, false], [false, true], [true, true]] {
        for bds in [false, true] {
            let mut node = marder_node(brakes, bds);
            let car = &mut node.vehicle;
            let mut state = car.state().unwrap();
            let count = 2 + usize::from(brakes[0]) + usize::from(brakes[1]) + 2 * usize::from(bds);
            assert_eq!(state.shaft_speeds.len(), count);
            state.shaft_speeds = (1..=count).map(|i| i as f64).collect();
            assert!(car.set_state(&state));
            assert_eq!(car.state().unwrap(), state);
            for invalid in [
                vec![0.; count - 1],
                vec![0.; count + 1],
                vec![f64::NAN; count],
            ] {
                let mut bad = state.clone();
                bad.bodies[0].pos.x += 1.;
                bad.shaft_speeds = invalid;
                assert!(!car.set_state(&bad));
                assert_eq!(car.state().unwrap(), state);
            }
            // Overwrite only the sprockets through a separate API. Brakes and BDS retain their markers.
            car.set_sprocket_speed(-7.);
            state.shaft_speeds[0] = -7.;
            state.shaft_speeds[1 + usize::from(brakes[0])] = -7.;
            assert_eq!(car.state().unwrap(), state);
        }
    }
}

#[test]
fn marder_json_matches_the_compiled_roller_step() {
    let all = parse_rows(include_str!("vehicle-cosim-tracked-rollers.csv"));
    assert_eq!(of(&all, 'F', 0).count(), 0);
    let wheels: Vec<_> = of(&all, 'C', 0)
        .map(|r| hit(r))
        .filter(|h| !matches!(h.a, 1 | 96))
        .collect();
    assert_eq!(wheels.len(), 80);
    for supplied in [false, true] {
        let mut node = marder_node([true; 2], false);
        let start = differences(&node.vehicle.state().unwrap(), &state(&all, 0));
        assert!(start.iter().all(|&e| e <= 1e-15), "{start:?}");
        if supplied {
            assert!(node.vehicle.set_wheel_contacts(&wheels));
        }
        node.advance(STEP).unwrap();
        let e = differences(&node.vehicle.state().unwrap(), &state(&all, 1));
        assert!(e.iter().zip(STATE).all(|(e, limit)| *e <= limit), "{e:?}");
        let mut reports = node.vehicle.contacts();
        assert_eq!(reports.len(), 124);
        let mut rollers = [0; 6];
        for row in of(&all, 'C', 0) {
            let want = hit(row);
            let got = take_nearest(&mut reports, &want);
            let (a, b) = (got.hit.contact, want.contact);
            assert!((a.point_a - b.point_a).norm() <= POINT);
            assert!((a.point_b - b.point_b).norm() <= POINT);
            assert!((a.depth - b.depth).abs() <= POINT);
            assert!((a.normal - b.normal).norm() <= POINT);
            let f = v3(&row[13..]);
            assert!((got.force - f).norm() <= FORCE * (1. + f.norm()));
            if let Some(i) = [16, 17, 18, 111, 112, 113]
                .iter()
                .position(|&id| id == want.a)
            {
                assert!(a.depth < 0. && got.force.norm() > 0.);
                rollers[i] += 1;
            }
        }
        assert_eq!(rollers, [6, 2, 2, 4, 4, 2]);
        assert!(reports.is_empty());
    }
}
